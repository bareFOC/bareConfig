//! Stage 3: Board Setup — Dynamic Hardware Drivers, Live Sensor Monitor & Per-Motor Diagnostics.
//!
//! 100% dynamically hydrated from any `BarefocBoardConfig` (1, 2, 3, or 4+ motors & sensors):
//! - Adaptive top motor rail (clean single-motor strip for 1-motor boards; N dynamic channel tabs for multi-motor boards)
//! - Left pane (52%): Per-motor Driver Enable/Disable toggle, specs, deadman Open-Loop test spin & Auto-Alignment
//! - Right pane (48%): Switchable `Sensors & Telemetry` (adaptive 1/2/2-col live dial bench, CFG Locked vs runtime IC selector,
//!   bus scan, `+ Add External Sensor`) and `Motor Diagnostics` (live FOC Vector Scope, SVPWM hexagon & phase metrics)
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
    SensorsTelemetry,
    MotorDiagnostics,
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
    (SensorType::None, "None / Disabled", "—"),
];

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
        let (name, ty, bus, addr, mag, locked) = match slot {
            0 => ("motor", SensorType::Mt6701, "SPI CS0", 0x00u8, 44.2f32, true),
            1 => ("ext0", SensorType::As5600, "I2C 0x36", 0x36u8, 41.8f32, false),
            2 => ("ext1", SensorType::Tmag5273, "I2C 0x35", 0x35u8, 39.5f32, false),
            _ => ("ext_out", SensorType::Mt6701, "SPI CS1", slot as u8, 43.0f32, false),
        };
        let chip = sensor_display_name(ty);
        Self {
            slot,
            name: name.to_string(),
            label: format!("{chip} ({bus})"),
            short_chip: chip.to_string(),
            bus_tag: bus.to_string(),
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
        if !self.cfg_locked {
            self.bus_tag = format!("0x{:02X}", self.bus_addr_or_cs);
        }
        self.label = format!("{} ({})", self.short_chip, self.bus_tag);
    }

    pub fn is_moving(&self) -> bool {
        self.activity_delta_rad > 0.035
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
            right_tab: BoardSetupRightTab::SensorsTelemetry,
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
            scan_status: "Live sensor telemetry streaming · hold CCW/CW to verify encoder response".to_string(),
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
    /// Dynamically hydrates motor drivers & sensor ports from any `BarefocBoardConfig`.
    pub fn sync_from_board_config(&mut self, cfg: &BarefocBoardConfig) {
        self.assign_board_name = cfg.board.name.clone();
        self.selected_motor_slot = 0;
        self.assign_motor_slot = 0;
        self.active_open_loop_motor = None;
        self.active_open_loop_dir = 0;

        // 1. Hydrate Sensors (compile-time `.cfg` ports first)
        let mut sensors: Vec<LiveSensorChannel> = Vec::new();
        let mut ordered_keys: Vec<&String> = cfg.sensor.keys().collect();
        ordered_keys.sort_by_key(|k| {
            let low = k.to_ascii_lowercase();
            if low == "motor" || low == "m0" {
                (0u8, low)
            } else if low.starts_with("motor") || low.starts_with('m') {
                (1u8, low)
            } else {
                (2u8, low)
            }
        });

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
                let chip = sensor_display_name(ty).to_string();
                sensors.push(LiveSensorChannel {
                    slot,
                    name: key.clone(),
                    label: format!("{chip} ({bus_tag})"),
                    short_chip: chip,
                    bus_tag,
                    sensor_type_id: ty as u8,
                    bus_addr_or_cs: addr,
                    cfg_locked,
                    user_added: false,
                    angle_rad: 0.0,
                    prev_angle_rad: 0.0,
                    activity_delta_rad: 0.0,
                    mag_field_mt: 43.0 - (slot as f32 * 1.2).rem_euclid(6.0),
                    crc_errors: 0,
                    present: true,
                });
            }
        }
        if sensors.is_empty() {
            sensors.push(LiveSensorChannel::default_for(0));
        }

        // 2. Hydrate Motor Drivers dynamically from `motor_driver_slots()`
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
                let default_sensor = if slot < sensors.len() {
                    Some(slot)
                } else {
                    Some(0)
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
                m.assigned_sensor_slot = default_sensor;
                motors.push(m);
            }
        }
        if motors.is_empty() {
            motors.push(MotorSlotConfig::default_for(0));
        }

        self.sensors = sensors;
        self.motors = motors;
        self.refresh_motor_sensor_labels();
        self.scan_status = format!(
            "{} motor driver(s) · {} sensor port(s) loaded from {}",
            self.motors.len(),
            self.sensors.len(),
            cfg.board.name
        );
        self.dirty = false;
    }

    pub fn refresh_motor_sensor_labels(&mut self) {
        for m in &mut self.motors {
            if let Some(s_idx) = m.assigned_sensor_slot {
                if let Some(s) = self.sensors.get(s_idx) {
                    m.assigned_sensor_label = format!("S{s_idx} · {}", s.label);
                } else {
                    m.assigned_sensor_slot = None;
                    m.assigned_sensor_label = "Unassigned".to_string();
                }
            } else {
                m.assigned_sensor_label = "Unassigned".to_string();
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
        self.scan_status = format!("Added external sensor port S{slot}. Pick IC type & bus address.");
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
        if idx >= self.sensors.len() || self.sensors.len() <= 1 || self.sensors[idx].cfg_locked {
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

        // Update dynamic sensor channels
        for (i, s) in self.sensors.iter_mut().enumerate() {
            let new_angle = data
                .dyn_sensor_angles
                .get(i)
                .copied()
                .or_else(|| data.sensor_angles.get(i).copied())
                .unwrap_or(s.angle_rad);
            let mut diff = (new_angle - s.prev_angle_rad).abs();
            if diff > PI {
                diff = (TAU - diff).abs();
            }
            s.prev_angle_rad = new_angle;
            s.angle_rad = new_angle;
            s.activity_delta_rad = (s.activity_delta_rad * 0.92 + diff).min(TAU);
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

        // Update dynamic motor telemetry snapshots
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
    }

    pub fn apply_discovered_sensors(&mut self, discovered: Vec<DiscoveredSensorInfo>) {
        self.scan_in_progress = false;
        self.scan_status = format!(
            "Found {} sensor(s) on bus · nudge a motor to confirm mapping",
            discovered.len()
        );
        for (idx, info) in discovered.iter().enumerate() {
            if let Some(s) = self.sensors.get_mut(idx) {
                if !s.cfg_locked {
                    s.sensor_type_id = info.sensor_type_id;
                    s.bus_addr_or_cs = info.bus_addr_or_cs;
                    s.refresh_labels();
                    s.present = true;
                }
            } else {
                let mut ch = LiveSensorChannel::new_external(idx);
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
            "Saved {} motor(s) & {} sensor(s) to flash NVM & {}.{}.ini",
            self.motors.len(),
            self.sensors.len(),
            self.assign_board_name,
            self.assign_profile_name
        );
        self.nvm_message = self.save_status.clone();
    }
}

/// Renders Stage 3: Board Setup with dynamic motor rail, hardware setup, live sensors & integrated motor diagnostics.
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
    let rail_h = 46.0;
    let gap = 12.0;

    let rail_rect = Rect::from_min_size(total_rect.min, Vec2::new(total_rect.width(), rail_h));
    let footer_rect = Rect::from_min_size(
        Pos2::new(total_rect.left(), (total_rect.bottom() - footer_h).max(rail_rect.bottom() + 120.0)),
        Vec2::new(total_rect.width(), footer_h),
    );
    let body_top = rail_rect.bottom() + gap;
    let body_h = (footer_rect.top() - gap - body_top).max(200.0);
    let body_rect = Rect::from_min_size(Pos2::new(total_rect.left(), body_top), Vec2::new(total_rect.width(), body_h));

    ui.allocate_rect(total_rect, egui::Sense::hover());

    // -------------------------------------------------------------------------
    // 1. DYNAMIC TOP MOTOR RAIL (Adapts to 1..N motors)
    // -------------------------------------------------------------------------
    ui.scope_builder(UiBuilder::new().max_rect(rail_rect), |ui| {
        render_motor_channel_rail(state, ui, worker, theme, surface, border, text_main, text_muted, success, warning);
    });

    // -------------------------------------------------------------------------
    // 2. MAIN 2-PANE CONSOLE (Left 52% Motor Driver & Test | Right 48% Sensors or Diagnostics)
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
                    ui.set_min_size(Vec2::new((left_w - 36.0).max(100.0), (body_rect.height() - 36.0).max(100.0)));
                    egui::ScrollArea::vertical()
                        .id_salt("board_setup_left_scroll")
                        .auto_shrink([false, false])
                        .show(ui, |ui| {
                            render_motor_bringup_pane(
                                state, ui, worker, theme, border, text_main, text_muted, accent, success, warning,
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
                    ui.set_min_size(Vec2::new((right_w - 36.0).max(100.0), (body_rect.height() - 36.0).max(100.0)));
                    render_right_pane_header(state, ui, theme, border, text_main, text_muted, accent);
                    ui.add_space(10.0);
                    egui::ScrollArea::vertical()
                        .id_salt("board_setup_right_scroll")
                        .auto_shrink([false, false])
                        .show(ui, |ui| match state.right_tab {
                            BoardSetupRightTab::SensorsTelemetry => {
                                render_sensor_bench_pane(
                                    state, ui, worker, theme, surface, border, text_main, text_muted, accent, success, warning,
                                );
                            }
                            BoardSetupRightTab::MotorDiagnostics => {
                                render_motor_diagnostics_pane(
                                    state, vector_scope, ui, theme, surface, border, text_main, text_muted, accent, success, warning,
                                );
                            }
                        });
                });
        });
    } else {
        ui.scope_builder(UiBuilder::new().max_rect(body_rect), |ui| {
            egui::ScrollArea::vertical()
                .id_salt("board_setup_compact_scroll")
                .auto_shrink([false, false])
                .show(ui, |ui| {
                    Frame::new()
                        .fill(surface)
                        .stroke(Stroke::new(1.0, border))
                        .corner_radius(CornerRadius::same(8))
                        .inner_margin(Margin::same(16))
                        .show(ui, |ui| {
                            render_motor_bringup_pane(
                                state, ui, worker, theme, border, text_main, text_muted, accent, success, warning,
                            );
                        });
                    ui.add_space(12.0);
                    Frame::new()
                        .fill(surface)
                        .stroke(Stroke::new(1.0, border))
                        .corner_radius(CornerRadius::same(8))
                        .inner_margin(Margin::same(16))
                        .show(ui, |ui| {
                            render_right_pane_header(state, ui, theme, border, text_main, text_muted, accent);
                            ui.add_space(10.0);
                            match state.right_tab {
                                BoardSetupRightTab::SensorsTelemetry => {
                                    render_sensor_bench_pane(
                                        state, ui, worker, theme, surface, border, text_main, text_muted, accent, success, warning,
                                    );
                                }
                                BoardSetupRightTab::MotorDiagnostics => {
                                    render_motor_diagnostics_pane(
                                        state, vector_scope, ui, theme, surface, border, text_main, text_muted, accent, success, warning,
                                    );
                                }
                            }
                        });
                });
        });
    }

    // -------------------------------------------------------------------------
    // 3. PINNED BOTTOM ACTION BAR
    // -------------------------------------------------------------------------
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
                        "Save to Board & Profile *"
                    } else {
                        "Save to Board & Profile"
                    };
                    let save_btn = egui::Button::new(
                        RichText::new(save_label)
                            .size(12.5)
                            .strong()
                            .color(if state.dirty { theme.primary_content() } else { text_main }),
                    )
                    .fill(if state.dirty { theme.primary() } else { theme.base_100() })
                    .stroke(Stroke::new(1.0, if state.dirty { theme.primary() } else { border }))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([196.0, 34.0], save_btn).clicked() {
                        state.save_board_and_profile(worker);
                    }

                    ui.add_space(10.0);
                    if !state.save_status.is_empty() {
                        ui.label(RichText::new(&state.save_status).size(12.0).color(success));
                    } else {
                        ui.label(
                            RichText::new("Writes motor enable/driver config, external sensors & alignment to flash + INI")
                                .size(11.5)
                                .color(text_muted),
                        );
                    }

                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        let next_btn = egui::Button::new(
                            RichText::new("Continue to Joints & Drive")
                                .size(12.5)
                                .strong()
                                .color(theme.primary_content()),
                        )
                        .fill(theme.primary())
                        .stroke(Stroke::new(1.0, theme.primary()))
                        .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([196.0, 34.0], next_btn).clicked() {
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
) {
    let total = state.motors.len();
    let (cal_count, enabled_count) = state.aligned_enabled_counts();

    // 1-motor board: clean single-motor hardware strip (zero phantom M1/M2/M3 tabs)
    if total == 1 {
        let m = &state.motors[0];
        Frame::new()
            .fill(surface)
            .stroke(Stroke::new(1.0, border))
            .corner_radius(CornerRadius::same(7))
            .inner_margin(Margin::symmetric(14, 10))
            .show(ui, |ui| {
                ui.set_min_width((ui.available_width() - 28.0).max(160.0));
                ui.horizontal(|ui| {
                    icons::render_icon(ui, "cpu", 16.0, theme.primary());
                    ui.add_space(4.0);
                    ui.label(
                        RichText::new(format!("M0 · {}", m.name))
                            .size(13.5)
                            .strong()
                            .color(text_main),
                    );
                    ui.label(
                        RichText::new(format!("({})  ·  {} PP", m.driver_ic, m.pole_pairs))
                            .monospace()
                            .size(11.5)
                            .color(text_muted),
                    );

                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        let (badge, col) = if !m.enabled {
                            ("Driver Disabled", warning)
                        } else if m.align_complete {
                            ("Aligned & Ready", success)
                        } else {
                            ("Enabled · Needs Alignment", text_muted)
                        };
                        ui.label(RichText::new(badge).monospace().size(11.5).strong().color(col));
                        ui.label(RichText::new("·").color(text_muted));
                        ui.label(
                            RichText::new(format!("{} sensor port(s)", state.sensors.len()))
                                .monospace()
                                .size(11.5)
                                .color(text_muted),
                        );
                    });
                });
            });
        return;
    }

    // Multi-motor board (2..N motors): dynamic channel rail
    let avail_w = ui.available_width().max(300.0);
    let slot_gap = 8.0;
    ui.horizontal(|ui| {
        let tabs_w = (avail_w - 200.0).max(240.0);
        let tab_w = ((tabs_w - slot_gap * (total.saturating_sub(1) as f32)) / (total as f32)).clamp(108.0, 184.0);

        for slot in 0..total {
            let m = &state.motors[slot];
            let selected = state.selected_motor_slot == slot;
            let status_txt = if !m.enabled {
                "Disabled".to_string()
            } else if m.align_complete {
                "Aligned".to_string()
            } else {
                m.assigned_sensor_slot
                    .map(|s| format!("S{s}"))
                    .unwrap_or_else(|| "No sensor".to_string())
            };

            let (rect, resp) = ui.allocate_exact_size(Vec2::new(tab_w, 42.0), egui::Sense::click());
            let fill = if selected {
                theme.primary()
            } else if resp.hovered() {
                theme.base_300()
            } else {
                surface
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

            let painter = ui.painter();
            painter.rect_filled(rect, CornerRadius::same(7), fill);
            painter.rect_stroke(rect, CornerRadius::same(7), Stroke::new(1.0, stroke_col), egui::StrokeKind::Inside);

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
            if slot + 1 < total {
                ui.add_space(slot_gap - 4.0);
            }
        }

        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            let summary = format!("{cal_count}/{enabled_count} enabled aligned");
            ui.label(
                RichText::new(summary)
                    .monospace()
                    .size(11.5)
                    .strong()
                    .color(if cal_count > 0 && cal_count == enabled_count {
                        success
                    } else {
                        text_muted
                    }),
            );
        });
    });
}

#[allow(clippy::too_many_arguments)]
fn render_right_pane_header(
    state: &mut CalibrationState,
    ui: &mut Ui,
    theme: &ThemeMode,
    border: egui::Color32,
    text_main: egui::Color32,
    text_muted: egui::Color32,
    accent: egui::Color32,
) {
    let slot = state.selected_motor_slot;
    let pane_w = ui.available_width().max(220.0);
    let btn_w = ((pane_w - 8.0) / 2.0).clamp(118.0, 210.0);
    ui.horizontal(|ui| {
        for (tab, label) in [
            (
                BoardSetupRightTab::SensorsTelemetry,
                format!("Sensors & Telemetry ({})", state.sensors.len()),
            ),
            (
                BoardSetupRightTab::MotorDiagnostics,
                format!("M{slot} Diagnostics"),
            ),
        ] {
            let active = state.right_tab == tab;
            let btn = egui::Button::new(
                RichText::new(label)
                    .size(12.5)
                    .strong()
                    .color(if active { accent } else { text_muted }),
            )
            .fill(if active { theme.base_100() } else { egui::Color32::TRANSPARENT })
            .stroke(Stroke::new(1.0, if active { accent } else { border }))
            .corner_radius(CornerRadius::same(6));
            if ui.add_sized([btn_w, 32.0], btn).clicked() {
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
    let pane_w = ui.available_width().max(260.0);

    // -------------------------------------------------------------------------
    // SECTION 1: DRIVER ENABLE & HARDWARE PARAMETERS
    // -------------------------------------------------------------------------
    ui.horizontal(|ui| {
        ui.label(
            RichText::new(format!("M{slot} · {}", state.motors[slot].name))
                .size(16.0)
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
            .fill(theme.base_100())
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
        ui.label(RichText::new("Commutation Sensor:").size(11.5).color(text_muted));
        ui.label(
            RichText::new(&state.motors[slot].assigned_sensor_label)
                .monospace()
                .size(11.5)
                .color(accent),
        );
    });
    ui.add_space(10.0);

    let motor_enabled = state.motors[slot].enabled;
    if !motor_enabled {
        Frame::new()
            .fill(theme.base_100())
            .stroke(Stroke::new(1.0, warning))
            .corner_radius(CornerRadius::same(6))
            .inner_margin(Margin::symmetric(12, 8))
            .show(ui, |ui| {
                ui.label(
                    RichText::new("Motor driver is disabled. Enable the driver above to run open-loop tests, align, or assign this motor to a joint.")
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
            .spacing([16.0, 10.0])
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

                ui.label(RichText::new("Align Voltage").size(12.5).color(text_muted));
                ui.horizontal(|ui| {
                    ui.spacing_mut().slider_width = (pane_w - 200.0).clamp(110.0, 220.0);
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

        ui.add_space(8.0);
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

    ui.add_space(14.0);
    ui.separator();
    ui.add_space(14.0);

    // -------------------------------------------------------------------------
    // SECTION 2: OPEN-LOOP TEST SPIN (DEADMAN HOLD)
    // -------------------------------------------------------------------------
    let is_spinning = state.active_open_loop_motor == Some(slot);
    ui.horizontal(|ui| {
        ui.label(
            RichText::new("Open-Loop Test Spin")
                .size(15.0)
                .strong()
                .color(text_main),
        );
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            let status = if is_spinning {
                if state.active_open_loop_dir < 0 {
                    "Spinning CCW — watch Sensors"
                } else {
                    "Spinning CW — watch Sensors"
                }
            } else {
                "Hold to spin & verify encoder"
            };
            ui.label(
                RichText::new(status)
                    .size(11.5)
                    .color(if is_spinning { accent } else { text_muted }),
            );
        });
    });
    ui.add_space(10.0);

    let mut desired_dir: i8 = 0;
    ui.add_enabled_ui(motor_enabled, |ui| {
        egui::Grid::new(format!("m_ol_sliders_{slot}"))
            .num_columns(2)
            .spacing([16.0, 8.0])
            .show(ui, |ui| {
                ui.label(RichText::new("Drive Voltage").size(12.5).color(text_muted));
                ui.horizontal(|ui| {
                    ui.spacing_mut().slider_width = (pane_w - 200.0).clamp(110.0, 220.0);
                    ui.add(
                        egui::Slider::new(&mut state.open_loop_voltage, 0.5..=6.0)
                            .step_by(0.1)
                            .suffix(" V"),
                    );
                });
                ui.end_row();

                ui.label(RichText::new("Test Speed").size(12.5).color(text_muted));
                ui.horizontal(|ui| {
                    ui.spacing_mut().slider_width = (pane_w - 200.0).clamp(110.0, 220.0);
                    ui.add(
                        egui::Slider::new(&mut state.open_loop_speed, 0.5..=15.0)
                            .step_by(0.5)
                            .suffix(" rad/s"),
                    );
                });
                ui.end_row();
            });

        ui.add_space(12.0);

        let stop_w = 88.0;
        let dir_w = ((pane_w - stop_w - 16.0) / 2.0).max(90.0);
        ui.horizontal(|ui| {
            let ccw_active = is_spinning && state.active_open_loop_dir == -1;
            let ccw_btn = egui::Button::new(
                RichText::new("Hold CCW")
                    .size(13.0)
                    .strong()
                    .color(if ccw_active { theme.primary_content() } else { text_main }),
            )
            .fill(if ccw_active { accent } else { theme.base_100() })
            .stroke(Stroke::new(1.0, if ccw_active { accent } else { border }))
            .corner_radius(CornerRadius::same(6));
            if ui.add_sized([dir_w, 38.0], ccw_btn).is_pointer_button_down_on() {
                desired_dir = -1;
            }

            let stop_btn = egui::Button::new(
                RichText::new("STOP").size(13.0).strong().color(theme.error()),
            )
            .fill(theme.base_100())
            .stroke(Stroke::new(1.0, theme.error()))
            .corner_radius(CornerRadius::same(6));
            if ui.add_sized([stop_w, 38.0], stop_btn).clicked() {
                desired_dir = 0;
                state.stop_open_loop(worker);
            }

            let cw_active = is_spinning && state.active_open_loop_dir == 1;
            let cw_btn = egui::Button::new(
                RichText::new("Hold CW")
                    .size(13.0)
                    .strong()
                    .color(if cw_active { theme.primary_content() } else { text_main }),
            )
            .fill(if cw_active { accent } else { theme.base_100() })
            .stroke(Stroke::new(1.0, if cw_active { accent } else { border }))
            .corner_radius(CornerRadius::same(6));
            if ui.add_sized([dir_w, 38.0], cw_btn).is_pointer_button_down_on() {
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

    ui.add_space(14.0);
    ui.separator();
    ui.add_space(14.0);

    // -------------------------------------------------------------------------
    // SECTION 3: ELECTRICAL AUTO-ALIGNMENT
    // -------------------------------------------------------------------------
    ui.horizontal(|ui| {
        ui.label(
            RichText::new("Electrical Auto-Alignment")
                .size(15.0)
                .strong()
                .color(text_main),
        );
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            let (badge, col) = if state.motors[slot].align_complete {
                ("Aligned", success)
            } else if state.motors[slot].align_in_progress {
                ("Aligning...", warning)
            } else {
                ("Not aligned", text_muted)
            };
            ui.label(RichText::new(badge).size(12.0).strong().color(col));
        });
    });
    ui.add_space(6.0);

    ui.add_enabled_ui(motor_enabled, |ui| {
        ui.checkbox(
            &mut state.safety_gate_confirmed,
            RichText::new("Motor shaft is unobstructed and safe to spin freely")
                .size(12.5)
                .color(text_main),
        );
        ui.add_space(10.0);

        ui.horizontal(|ui| {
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
                    .size(13.0)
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
                        "Zero {:.1}° · {} · {} PP",
                        m.zero_angle_rad.to_degrees(),
                        dir_str,
                        m.validated_pole_pairs
                    ))
                    .monospace()
                    .size(12.0)
                    .color(success),
                );
            }
        });
    });
}

#[allow(clippy::too_many_arguments)]
fn render_sensor_bench_pane(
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
    let target_motor = state.selected_motor_slot.min(state.motors.len().saturating_sub(1));

    // Action strip: Scan Buses + Add External Sensor
    ui.horizontal(|ui| {
        icons::render_icon(ui, "compass", 16.0, accent);
        ui.add_space(2.0);
        ui.label(
            RichText::new("Live Sensor Bench")
                .size(14.5)
                .strong()
                .color(text_main),
        );
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            let add_btn = egui::Button::new(RichText::new("+ External Sensor").size(11.5).strong().color(accent))
                .fill(theme.base_100())
                .stroke(Stroke::new(1.0, accent))
                .corner_radius(CornerRadius::same(5));
            if ui.add_sized([122.0, 26.0], add_btn).clicked() {
                state.add_external_sensor(worker);
            }

            let scan_lbl = if state.scan_in_progress { "Scanning..." } else { "Scan Buses" };
            let scan_btn = egui::Button::new(RichText::new(scan_lbl).size(11.5).color(text_main))
                .fill(theme.base_100())
                .stroke(Stroke::new(1.0, border))
                .corner_radius(CornerRadius::same(5));
            if ui.add_enabled(!state.scan_in_progress, scan_btn).clicked() {
                state.scan_in_progress = true;
                state.scan_status = "Scanning I2C & SPI buses...".to_string();
                worker.send(WorkerCommand::ScanSensors { node_id: 1 });
            }
        });
    });
    ui.add_space(3.0);
    ui.label(RichText::new(&state.scan_status).size(11.5).color(text_muted));
    ui.add_space(10.0);

    // Adaptive Grid: 1 sensor = spacious full-width; 2+ sensors = clean 2-column grid (when wide enough)
    let count = state.sensors.len();
    let avail_w = ui.available_width().max(240.0);
    let tile_gap = 10.0;
    let two_col = count >= 2 && avail_w >= 340.0;
    let tile_w = if two_col {
        ((avail_w - tile_gap) / 2.0).floor()
    } else {
        avail_w
    };

    let mut remove_sensor_idx: Option<usize> = None;

    if two_col {
        let mut idx = 0;
        while idx < count {
            let first = idx;
            let second_opt = if idx + 1 < count { Some(idx + 1) } else { None };
            ui.horizontal_top(|ui| {
                if render_sensor_dial_tile(
                    state, first, target_motor, tile_w, ui, worker, theme, surface, border, text_main, text_muted, accent, success, warning,
                ) {
                    remove_sensor_idx = Some(first);
                }
                if let Some(second) = second_opt {
                    ui.add_space(tile_gap - 4.0);
                    if render_sensor_dial_tile(
                        state, second, target_motor, tile_w, ui, worker, theme, surface, border, text_main, text_muted, accent, success, warning,
                    ) {
                        remove_sensor_idx = Some(second);
                    }
                }
            });
            ui.add_space(tile_gap);
            idx += 2;
        }
    } else {
        for idx in 0..count {
            if render_sensor_dial_tile(
                state, idx, target_motor, tile_w, ui, worker, theme, surface, border, text_main, text_muted, accent, success, warning,
            ) {
                remove_sensor_idx = Some(idx);
            }
            ui.add_space(tile_gap);
        }
    }

    if let Some(rm) = remove_sensor_idx {
        state.remove_external_sensor(rm, worker);
    }
}

/// Returns `true` if user requested removing this external sensor.
#[allow(clippy::too_many_arguments)]
fn render_sensor_dial_tile(
    state: &mut CalibrationState,
    idx: usize,
    target_motor: usize,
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
    let is_linked = state.motors[target_motor].assigned_sensor_slot == Some(idx);
    let tile_border = if is_moving {
        accent
    } else if is_linked {
        success
    } else {
        border
    };

    // Slightly taller tile when runtime-configurable so IC type & address controls sit cleanly
    let tile_h = if sensor.cfg_locked { 184.0 } else { 216.0 };
    let (outer_rect, _) = ui.allocate_exact_size(Vec2::new(tile_w, tile_h), egui::Sense::hover());

    ui.scope_builder(UiBuilder::new().max_rect(outer_rect), |ui| {
        Frame::new()
            .fill(theme.base_100())
            .stroke(Stroke::new(if is_moving { 1.5 } else { 1.0 }, tile_border))
            .corner_radius(CornerRadius::same(7))
            .inner_margin(Margin::same(11))
            .show(ui, |ui| {
                let inner_w = (tile_w - 22.0).max(80.0);
                ui.set_min_size(Vec2::new(inner_w, tile_h - 22.0));

                // Row 1: Port identity (S0 · motor) + CFG Locked / External + Magnet mT
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new(format!("S{idx} · {}", sensor.name))
                            .monospace()
                            .size(12.0)
                            .strong()
                            .color(if is_moving { accent } else { text_main }),
                    );
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        if sensor.user_added && !sensor.cfg_locked {
                            if ui
                                .add(
                                    egui::Button::new(RichText::new("×").size(12.0).color(theme.error()))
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

                ui.add_space(5.0);

                // Row 2: Live 58px Rotor Dial + Angle / Motion Delta + Lock Badge
                ui.horizontal(|ui| {
                    let (dial_rect, _) = ui.allocate_exact_size(Vec2::splat(58.0), egui::Sense::hover());
                    let painter = ui.painter();
                    let c = dial_rect.center();
                    let r = 25.0;
                    painter.circle_filled(c, r, surface);
                    painter.circle_stroke(c, r, Stroke::new(1.4, tile_border));

                    for k in 0..4 {
                        let a = (k as f32) * (PI * 0.5);
                        let p0 = Pos2::new(c.x + (r - 4.0) * a.cos(), c.y + (r - 4.0) * a.sin());
                        let p1 = Pos2::new(c.x + r * a.cos(), c.y + r * a.sin());
                        painter.line_segment([p0, p1], Stroke::new(1.0, border));
                    }

                    let tip = Pos2::new(
                        c.x + (r - 5.0) * sensor.angle_rad.cos(),
                        c.y + (r - 5.0) * sensor.angle_rad.sin(),
                    );
                    painter.line_segment([c, tip], Stroke::new(2.4, if is_moving { accent } else { theme.primary() }));
                    painter.circle_filled(c, 2.8, text_main);

                    ui.add_space(6.0);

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
                                RichText::new(format!("{} · Configurable", sensor.bus_tag))
                                    .monospace()
                                    .size(10.5)
                                    .color(accent),
                            );
                        }
                    });
                });

                // Row 3: Runtime Sensor IC + Bus Addr/CS picker for external / unconfigured ports
                if !sensor.cfg_locked {
                    ui.add_space(6.0);
                    let mut port_changed = false;
                    let cur_ty = SensorType::try_from(state.sensors[idx].sensor_type_id).unwrap_or(SensorType::None);
                    ui.horizontal(|ui| {
                        let combo_w = (inner_w - 72.0).clamp(84.0, 155.0);
                        egui::ComboBox::from_id_salt(format!("sensor_ic_cb_{idx}"))
                            .selected_text(sensor_display_name(cur_ty))
                            .width(combo_w)
                            .show_ui(ui, |ui| {
                                for &(ty, name, bus) in RUNTIME_SENSOR_CHOICES {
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
                        state.refresh_motor_sensor_labels();
                        state.dirty = true;
                        worker.send(WorkerCommand::ConfigureSensorPort {
                            node_id: 1,
                            sensor_slot: idx,
                            sensor_type: state.sensors[idx].sensor_type_id,
                            bus_addr_or_cs: state.sensors[idx].bus_addr_or_cs,
                        });
                    }
                } else {
                    ui.add_space(4.0);
                    ui.label(
                        RichText::new(format!("Bus: {}", sensor.bus_tag))
                            .monospace()
                            .size(10.5)
                            .color(text_muted),
                    );
                }

                ui.add_space(8.0);

                // Bottom full-width one-click Assign button
                let highlight = is_moving && !is_linked;
                let btn_label = if is_linked {
                    format!("Linked to M{target_motor}")
                } else {
                    format!("Assign to M{target_motor}")
                };
                let btn = egui::Button::new(
                    RichText::new(btn_label).size(11.5).strong().color(if highlight {
                        theme.primary_content()
                    } else if is_linked {
                        success
                    } else {
                        text_main
                    }),
                )
                .fill(if highlight { theme.primary() } else { surface })
                .stroke(Stroke::new(
                    1.0,
                    if highlight {
                        theme.primary()
                    } else if is_linked {
                        success
                    } else {
                        border
                    },
                ))
                .corner_radius(CornerRadius::same(6));

                if ui.add_sized([inner_w, 28.0], btn).clicked() {
                    let s_label = state.sensors[idx].label.clone();
                    let s_ty = state.sensors[idx].sensor_type_id;
                    let s_addr = state.sensors[idx].bus_addr_or_cs;
                    state.motors[target_motor].assigned_sensor_slot = Some(idx);
                    state.motors[target_motor].assigned_sensor_label = format!("S{idx} · {s_label}");
                    state.dirty = true;
                    worker.send(WorkerCommand::AssignSensorToMotor {
                        node_id: 1,
                        motor_slot: target_motor,
                        sensor_type: s_ty,
                        bus_addr_or_cs: s_addr,
                        board_name: state.assign_board_name.clone(),
                        profile_name: state.assign_profile_name.clone(),
                        ini_path: None,
                        save_to_flash: false,
                    });
                }
            });
    });

    remove_clicked
}

/// Contextual Per-Motor Hardware Diagnostics integrated directly inside Board Setup.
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
        icons::render_icon(ui, "bolt", 16.0, accent);
        ui.add_space(2.0);
        ui.label(
            RichText::new(format!("M{slot} · {} Live FOC Diagnostics", m.name))
                .size(14.5)
                .strong()
                .color(text_main),
        );
    });
    ui.add_space(6.0);

    // Compact 4-metric readout row
    Frame::new()
        .fill(theme.base_100())
        .stroke(Stroke::new(1.0, border))
        .corner_radius(CornerRadius::same(7))
        .inner_margin(Margin::symmetric(12, 8))
        .show(ui, |ui| {
            ui.set_min_width((ui.available_width() - 24.0).max(160.0));
            egui::Grid::new(format!("m_diag_metrics_{slot}"))
                .num_columns(4)
                .spacing([14.0, 4.0])
                .show(ui, |ui| {
                    ui.label(RichText::new("Rotor").size(10.5).color(text_muted));
                    ui.label(RichText::new("Current Iq / Id").size(10.5).color(text_muted));
                    ui.label(RichText::new("Bus Supply").size(10.5).color(text_muted));
                    ui.label(RichText::new("MOSFET Temp").size(10.5).color(text_muted));
                    ui.end_row();

                    ui.label(
                        RichText::new(format!("{deg:5.1}° · {rpm:.0} RPM"))
                            .monospace()
                            .size(11.5)
                            .strong()
                            .color(text_main),
                    );
                    ui.label(
                        RichText::new(format!("{:+.2} / {:+.2} A", m.live_iq, m.live_id))
                            .monospace()
                            .size(11.5)
                            .strong()
                            .color(accent),
                    );
                    ui.label(
                        RichText::new(format!("{:.2} V · {:.2} A", state.last_bus_voltage, state.last_bus_current))
                            .monospace()
                            .size(11.5)
                            .color(text_main),
                    );
                    let temp_col = if state.last_temp_mosfet > 75.0 { warning } else { success };
                    ui.label(
                        RichText::new(format!("{:.1} °C", state.last_temp_mosfet))
                            .monospace()
                            .size(11.5)
                            .strong()
                            .color(temp_col),
                    );
                    ui.end_row();
                });
        });

    ui.add_space(10.0);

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
    let _ = surface;
    col3_vector_scope::render_vector_scopes(vector_scope, ui, theme);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dynamic_board_hydration_scales_to_cfg() {
        let cfg = crate::bsp::schema::parse_barefoc_cfg(crate::setup::cfg_editor::DEFAULT_MINIATA_SAMPLE)
            .expect("valid sample cfg");
        let mut cal = CalibrationState::default();
        cal.sync_from_board_config(&cfg);
        assert_eq!(cal.motors.len(), cfg.total_motor_channels());
        assert_eq!(cal.sensors.len(), cfg.sensor.len().max(1));
        assert!(cal.motors[0].enabled);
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
