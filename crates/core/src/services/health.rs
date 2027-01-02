//! Board health, fault decoding, fault history, capabilities, and safety limit register codec.

use serde::{Deserialize, Serialize};

use crate::engine::registers;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DecodedFault {
    pub code: String,
    pub description: String,
    pub extended: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FaultHistoryEntry {
    pub slot: usize,
    pub code: u16,
    pub label: String,
    pub timestamp_s: u32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HardwareCapabilitiesView {
    pub raw_mask: u32,
    pub features: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SafetyLimitsConfig {
    pub current_limit_a: f32,
    pub velocity_limit_rad_s: f32,
    pub acceleration_limit_rad_s2: f32,
    pub voltage_limit_v: f32,
    pub temp_limit_mosfet_c: f32,
    pub temp_limit_mcu_c: f32,
    pub temp_limit_motor_c: f32,
    pub min_bus_voltage_v: f32,
    pub max_bus_voltage_v: f32,
    pub watchdog_timeout_ms: u16,
    pub in_position_band_rad: f32,
    pub position_deadband_rad: f32,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct SafetyLimitsPatch {
    pub current_limit_a: Option<f32>,
    pub velocity_limit_rad_s: Option<f32>,
    pub acceleration_limit_rad_s2: Option<f32>,
    pub voltage_limit_v: Option<f32>,
    pub temp_limit_mosfet_c: Option<f32>,
    pub temp_limit_mcu_c: Option<f32>,
    pub temp_limit_motor_c: Option<f32>,
    pub min_bus_voltage_v: Option<f32>,
    pub max_bus_voltage_v: Option<f32>,
    pub watchdog_timeout_ms: Option<u16>,
    pub in_position_band_rad: Option<f32>,
    pub position_deadband_rad: Option<f32>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BoardHealthSnapshot {
    pub node_id: u8,
    pub nominal: bool,
    pub error_mask: u16,
    pub ext_error_mask: u32,
    pub active_faults: Vec<DecodedFault>,
    pub fault_history: Vec<FaultHistoryEntry>,
    pub bus_voltage_v: f32,
    pub bus_current_a: f32,
    pub bus_power_w: f32,
    pub energy_wh: f32,
    pub temp_mosfet_c: f32,
    pub temp_mcu_c: f32,
    pub temp_motor_c: f32,
    pub loop_exec_us: u16,
    pub loop_jitter_us: u16,
    pub cpu_load_pct: u8,
    pub uptime_hours: f32,
    pub total_revolutions: f64,
    pub led_on: bool,
    pub capabilities: HardwareCapabilitiesView,
    pub safety_limits: SafetyLimitsConfig,
}

fn read_u8(table: &[u8], addr: u16) -> u8 {
    table.get(addr as usize).copied().unwrap_or(0)
}

fn read_u16(table: &[u8], addr: u16) -> u16 {
    let i = addr as usize;
    if i + 2 <= table.len() {
        u16::from_le_bytes([table[i], table[i + 1]])
    } else {
        0
    }
}

fn read_u32(table: &[u8], addr: u16) -> u32 {
    let i = addr as usize;
    if i + 4 <= table.len() {
        u32::from_le_bytes([table[i], table[i + 1], table[i + 2], table[i + 3]])
    } else {
        0
    }
}

fn read_f32(table: &[u8], addr: u16) -> f32 {
    let i = addr as usize;
    if i + 4 <= table.len() {
        f32::from_le_bytes([table[i], table[i + 1], table[i + 2], table[i + 3]])
    } else {
        0.0
    }
}

fn read_f64(table: &[u8], addr: u16) -> f64 {
    let i = addr as usize;
    if i + 8 <= table.len() {
        let mut arr = [0u8; 8];
        arr.copy_from_slice(&table[i..i + 8]);
        f64::from_le_bytes(arr)
    } else {
        0.0
    }
}

/// Canonical active fault bitmask decoder shared across MCP, CLI, and GUI Board Health.
pub fn decode_active_faults(err: u16, ext: u32) -> Vec<DecodedFault> {
    let mut out = Vec::new();
    let base_flags: &[(u16, &str, &str)] = &[
        (registers::error_flags::OVERCURRENT, "OVERCURRENT", "Motor current exceeded limit; outputs disarmed"),
        (registers::error_flags::OVERHEAT, "OVERHEAT", "Thermal limit tripped; outputs shut down"),
        (registers::error_flags::OVERVOLTAGE, "OVERVOLTAGE", "DC bus voltage exceeded MaxBusVoltage"),
        (registers::error_flags::UNDERVOLTAGE, "UNDERVOLTAGE", "DC bus voltage dropped below MinBusVoltage"),
        (registers::error_flags::POSITION_LIMIT, "POSITION_LIMIT", "Target exceeded soft position bounds"),
        (registers::error_flags::VELOCITY_LIMIT, "VELOCITY_LIMIT", "Velocity exceeded safety ceiling"),
        (registers::error_flags::DRIVER_FAULT, "DRIVER_FAULT", "Hardware gate-driver bridge fault asserted"),
        (registers::error_flags::FLASH_CORRUPT, "FLASH_CORRUPT", "NVM header CRC32 invalid; defaults loaded"),
        (registers::error_flags::OVERHEAT_MOSFET, "OVERHEAT_MOSFET", "Power inverter MOSFET stage over-temp"),
        (registers::error_flags::OVERHEAT_MOTOR, "OVERHEAT_MOTOR", "Motor stator windings over-temp"),
        (registers::error_flags::OVERHEAT_MCU, "OVERHEAT_MCU", "MCU silicon over-temp"),
        (registers::error_flags::STALL, "STALL", "Rotor stalled under sustained drive effort"),
        (registers::error_flags::SENSOR_FAULT, "SENSOR_FAULT", "Encoder disconnected, CRC error, or magnet fault"),
        (registers::error_flags::COMM_TIMEOUT, "COMM_TIMEOUT", "Host bus watchdog expired"),
        (registers::error_flags::DESYNC, "DESYNC", "Stepper following-error desync exceeded threshold"),
    ];
    for &(mask, code, description) in base_flags {
        if (err & mask) != 0 {
            out.push(DecodedFault {
                code: code.to_string(),
                description: description.to_string(),
                extended: false,
            });
        }
    }

    let ext_flags: &[(u32, &str, &str)] = &[
        (registers::ERR_EXT_STALL_DETECTED, "EXT_STALL_DETECTED", "Extended stall detector tripped"),
        (registers::ERR_EXT_BUS_WATCHDOG, "EXT_BUS_WATCHDOG", "Extended host watchdog timeout"),
        (registers::ERR_EXT_SENSOR_LOSS, "EXT_SENSOR_LOSS", "Extended encoder link loss"),
        (registers::ERR_EXT_MAGNET_FAULT, "EXT_MAGNET_FAULT", "Magnetic encoder field out of range"),
        (registers::ERR_EXT_PHASE_OPEN, "EXT_PHASE_OPEN", "Open motor phase continuity detected"),
    ];
    for &(mask, code, description) in ext_flags {
        if (ext & mask) != 0 {
            out.push(DecodedFault {
                code: code.to_string(),
                description: description.to_string(),
                extended: true,
            });
        }
    }
    out
}

pub fn decode_fault_history(table: &[u8]) -> Vec<FaultHistoryEntry> {
    let mut entries = Vec::new();
    let base = registers::REG_FAULT_HISTORY;
    for slot in 0..4usize {
        let off = base + (slot as u16) * 8;
        let code = read_u16(table, off);
        let ts = read_u32(table, off + 4);
        if code != 0 || ts != 0 {
            let decoded = decode_active_faults(code, 0);
            let label = if decoded.is_empty() {
                format!("FAULT_0x{code:04X}")
            } else {
                decoded
                    .into_iter()
                    .map(|f| f.code)
                    .collect::<Vec<_>>()
                    .join("|")
            };
            entries.push(FaultHistoryEntry {
                slot,
                code,
                label,
                timestamp_s: ts,
            });
        }
    }
    entries
}

pub fn decode_safety_limits(table: &[u8]) -> SafetyLimitsConfig {
    SafetyLimitsConfig {
        current_limit_a: read_f32(table, registers::REG_CURRENT_LIMIT),
        velocity_limit_rad_s: read_f32(table, registers::REG_VELOCITY_LIMIT),
        acceleration_limit_rad_s2: read_f32(table, registers::REG_ACCELERATION_LIMIT),
        voltage_limit_v: read_f32(table, registers::REG_VOLTAGE_LIMIT),
        temp_limit_mosfet_c: read_f32(table, registers::REG_TEMP_LIMIT_MOSFET),
        temp_limit_mcu_c: read_f32(table, registers::REG_TEMP_LIMIT_MCU),
        temp_limit_motor_c: read_f32(table, registers::REG_TEMP_LIMIT_MOTOR),
        min_bus_voltage_v: read_f32(table, registers::REG_MIN_BUS_VOLTAGE),
        max_bus_voltage_v: read_f32(table, registers::REG_MAX_BUS_VOLTAGE),
        watchdog_timeout_ms: read_u16(table, registers::REG_WATCHDOG_TIMEOUT_MS),
        in_position_band_rad: read_f32(table, registers::REG_IN_POSITION_BAND),
        position_deadband_rad: read_f32(table, registers::REG_POSITION_DEADBAND),
    }
}

pub fn encode_safety_limits_patch(patch: &SafetyLimitsPatch) -> Result<Vec<(u16, Vec<u8>)>, String> {
    let mut writes = Vec::new();
    let mut push_f32 = |addr: u16, name: &str, v: Option<f32>| -> Result<(), String> {
        if let Some(val) = v {
            if !val.is_finite() || val < 0.0 {
                return Err(format!("{name} must be finite and non-negative"));
            }
            writes.push((addr, val.to_le_bytes().to_vec()));
        }
        Ok(())
    };

    push_f32(registers::REG_CURRENT_LIMIT, "current_limit_a", patch.current_limit_a)?;
    push_f32(registers::REG_VELOCITY_LIMIT, "velocity_limit_rad_s", patch.velocity_limit_rad_s)?;
    push_f32(registers::REG_ACCELERATION_LIMIT, "acceleration_limit_rad_s2", patch.acceleration_limit_rad_s2)?;
    push_f32(registers::REG_VOLTAGE_LIMIT, "voltage_limit_v", patch.voltage_limit_v)?;
    push_f32(registers::REG_TEMP_LIMIT_MOSFET, "temp_limit_mosfet_c", patch.temp_limit_mosfet_c)?;
    push_f32(registers::REG_TEMP_LIMIT_MCU, "temp_limit_mcu_c", patch.temp_limit_mcu_c)?;
    push_f32(registers::REG_TEMP_LIMIT_MOTOR, "temp_limit_motor_c", patch.temp_limit_motor_c)?;
    push_f32(registers::REG_MIN_BUS_VOLTAGE, "min_bus_voltage_v", patch.min_bus_voltage_v)?;
    push_f32(registers::REG_MAX_BUS_VOLTAGE, "max_bus_voltage_v", patch.max_bus_voltage_v)?;
    push_f32(registers::REG_IN_POSITION_BAND, "in_position_band_rad", patch.in_position_band_rad)?;
    push_f32(registers::REG_POSITION_DEADBAND, "position_deadband_rad", patch.position_deadband_rad)?;

    if let Some(wd) = patch.watchdog_timeout_ms {
        writes.push((registers::REG_WATCHDOG_TIMEOUT_MS, wd.to_le_bytes().to_vec()));
    }
    Ok(writes)
}

pub fn decode_board_health(
    node_id: u8,
    table: &[u8],
    live_bus_v: f32,
    live_bus_a: f32,
    live_temp_mosfet_c: f32,
    live_temp_mcu_c: f32,
) -> BoardHealthSnapshot {
    let error_mask = read_u16(table, registers::REG_HARDWARE_ERROR_STATUS);
    let ext_error_mask = read_u32(table, registers::REG_HARDWARE_ERROR_STATUS_EXT);
    decode_board_health_with_errors(
        node_id,
        table,
        error_mask,
        ext_error_mask,
        live_bus_v,
        live_bus_a,
        live_temp_mosfet_c,
        live_temp_mcu_c,
    )
}

/// Decode board health over MultiBus using the live `MB_HARDWARE_ERROR_STATUS` (`0x0114`) u16
/// instead of legacy `REG_HARDWARE_ERROR_STATUS*` offsets.
pub fn decode_board_health_multibus(
    node_id: u8,
    table: &[u8],
    mb_hw_error: u16,
    live_bus_v: f32,
    live_bus_a: f32,
    live_temp_mosfet_c: f32,
    live_temp_mcu_c: f32,
) -> BoardHealthSnapshot {
    decode_board_health_with_errors(
        node_id,
        table,
        mb_hw_error,
        0,
        live_bus_v,
        live_bus_a,
        live_temp_mosfet_c,
        live_temp_mcu_c,
    )
}

fn decode_board_health_with_errors(
    node_id: u8,
    table: &[u8],
    error_mask: u16,
    ext_error_mask: u32,
    live_bus_v: f32,
    live_bus_a: f32,
    live_temp_mosfet_c: f32,
    live_temp_mcu_c: f32,
) -> BoardHealthSnapshot {
    let active_faults = decode_active_faults(error_mask, ext_error_mask);
    let fault_history = decode_fault_history(table);

    let table_v = read_f32(table, registers::REG_PRESENT_BUS_VOLTAGE);
    let bus_voltage_v = if live_bus_v > 0.1 { live_bus_v } else { table_v };
    let bus_current_a = if live_bus_a.abs() > 0.001 {
        live_bus_a
    } else {
        read_f32(table, registers::REG_PRESENT_BUS_CURRENT)
    };
    let table_mosfet = read_u16(table, registers::REG_PRESENT_TEMPERATURE) as f32;
    let temp_mosfet_c = if live_temp_mosfet_c > 0.1 {
        live_temp_mosfet_c
    } else {
        table_mosfet
    };
    let table_mcu = read_f32(table, registers::REG_PRESENT_TEMP_MCU);
    let temp_mcu_c = if live_temp_mcu_c > 0.1 {
        live_temp_mcu_c
    } else {
        table_mcu
    };

    let cap_mask = read_u32(table, registers::REG_HARDWARE_CAPABILITIES);
    let cap_defs: &[(u32, &str)] = &[
        (1 << 0, "FOC_3PHASE"),
        (1 << 1, "CURRENT_SENSE"),
        (1 << 2, "TEMP_MOSFET"),
        (1 << 3, "TEMP_MCU"),
        (1 << 4, "CAN_FD"),
        (1 << 5, "I3C_TARGET"),
        (1 << 6, "MULTIBUS_UART"),
        (1 << 7, "BRAKE_RESISTOR"),
    ];
    let features = cap_defs
        .iter()
        .filter(|&&(bit, _)| (cap_mask & bit) != 0)
        .map(|&(_, name)| name.to_string())
        .collect();

    BoardHealthSnapshot {
        node_id,
        nominal: active_faults.is_empty(),
        error_mask,
        ext_error_mask,
        active_faults,
        fault_history,
        bus_voltage_v,
        bus_current_a,
        bus_power_w: bus_voltage_v * bus_current_a,
        energy_wh: read_f32(table, registers::REG_ACCUMULATED_ENERGY),
        temp_mosfet_c,
        temp_mcu_c,
        temp_motor_c: read_f32(table, registers::REG_PRESENT_TEMP_MOTOR),
        loop_exec_us: read_u16(table, registers::REG_LOOP_TIME_US),
        loop_jitter_us: read_u16(table, registers::REG_MAX_LOOP_JITTER_US),
        cpu_load_pct: read_u8(table, registers::REG_CPU_LOAD_PCT),
        uptime_hours: read_f32(table, registers::REG_TOTAL_OPERATING_HOURS),
        total_revolutions: read_f64(table, registers::REG_TOTAL_REVOLUTIONS),
        led_on: read_u8(table, registers::REG_LED) != 0,
        capabilities: HardwareCapabilitiesView {
            raw_mask: cap_mask,
            features,
        },
        safety_limits: decode_safety_limits(table),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decodes_faults_and_encodes_safety_limits() {
        let faults = decode_active_faults(
            registers::error_flags::OVERCURRENT | registers::error_flags::OVERVOLTAGE,
            registers::ERR_EXT_SENSOR_LOSS,
        );
        assert_eq!(faults.len(), 3);
        assert!(faults.iter().any(|f| f.code == "OVERCURRENT"));
        assert!(faults.iter().any(|f| f.code == "EXT_SENSOR_LOSS"));

        let writes = encode_safety_limits_patch(&SafetyLimitsPatch {
            current_limit_a: Some(4.5),
            watchdog_timeout_ms: Some(500),
            ..Default::default()
        })
        .unwrap();
        assert_eq!(writes.len(), 2);
    }

    #[test]
    fn multibus_health_uses_mb_hw_error_not_legacy_offsets() {
        let mut table = vec![0u8; registers::CONTROL_TABLE_SIZE];
        let ext_off = registers::REG_HARDWARE_ERROR_STATUS_EXT as usize;
        let fake_ext = registers::ERR_EXT_STALL_DETECTED | registers::ERR_EXT_BUS_WATCHDOG;
        table[ext_off..ext_off + 4].copy_from_slice(&fake_ext.to_le_bytes());

        let legacy = decode_board_health(0x26, &table, 24.0, 0.0, 30.0, 32.0);
        assert!(!legacy.nominal);

        let mb_clean = decode_board_health_multibus(0x26, &table, 0, 24.0, 0.0, 30.0, 32.0);
        assert!(mb_clean.nominal);
        assert_eq!(mb_clean.error_mask, 0);
        assert_eq!(mb_clean.ext_error_mask, 0);
        assert!(mb_clean.active_faults.is_empty());

        let mb_fault = decode_board_health_multibus(
            0x26,
            &table,
            registers::error_flags::OVERCURRENT,
            24.0,
            0.0,
            30.0,
            32.0,
        );
        assert!(!mb_fault.nominal);
        assert_eq!(mb_fault.error_mask, registers::error_flags::OVERCURRENT);
        assert_eq!(mb_fault.ext_error_mask, 0);
        assert_eq!(mb_fault.active_faults.len(), 1);
        assert_eq!(mb_fault.active_faults[0].code, "OVERCURRENT");
    }
}
