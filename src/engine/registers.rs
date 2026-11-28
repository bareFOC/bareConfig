//! Canonical BareFOC control-table register map for `bareConfig`.
//!
//! Re-exports `barefoc_master::registers::*` and defines the full 512-byte
//! `barefoc-core/src/control_table.rs` + `barefoc-multibus` register offsets
//! so `worker.rs`, `col1_diagram.rs`, and `col3_hex_inspector.rs` share a single
//! source of truth without address collisions.

pub use barefoc_master::registers::{
    error_flags, CommandBlock, OperatingMode, SensorStatus, TopologyPreset, BROADCAST_ID,
    CAP_BRAKE_CHOPPER, CAP_CURRENT_SENSE, CAP_DUAL_ENCODER, CAP_MAGNETIC_DIAGNOSTICS,
    CAP_POWER_TELEMETRY, CAP_RTOS_PROFILING, CAP_TEMPERATURE, CAP_WATCHDOG, CMD_SAVE_CONFIG,
    COMMAND_BLOCK_LEN, CONTROL_TABLE_SIZE, DXL2_HEADER, ERR_EXT_BUS_WATCHDOG,
    ERR_EXT_MAGNET_FAULT, ERR_EXT_PHASE_OPEN, ERR_EXT_SENSOR_LOSS, ERR_EXT_STALL_DETECTED,
    INST_ACTION, INST_PING, INST_READ, INST_SYNC_WRITE, INST_WRITE, MAX_JOINTS,
    REG_ACCELERATION_LIMIT, REG_ACCUMULATED_ENERGY, REG_BRAKE_CHOPPER_DUTY, REG_COMMAND_BLOCK,
    REG_CPU_LOAD_PCT, REG_CURRENT_LIMIT, REG_FAULT_HISTORY, REG_FAULT_HISTORY_END,
    REG_FIRMWARE_VERSION, REG_FOC_ID_MEASURED, REG_FOC_IQ_MEASURED, REG_GEAR_DEFLECTION,
    REG_GOAL_CURRENT, REG_GOAL_POSITION, REG_GOAL_TORQUE_FF, REG_GOAL_VELOCITY,
    REG_GOAL_VOLTAGE, REG_HARDWARE_CAPABILITIES, REG_HARDWARE_ERROR_STATUS,
    REG_HARDWARE_ERROR_STATUS_EXT, REG_HARDWARE_UID, REG_IMPEDANCE_KD, REG_IMPEDANCE_KP,
    REG_IN_POSITION_BAND, REG_JOINT_TARGET_BASE, REG_LOOP_TIME_US, REG_MAG_FIELD_MAGNITUDE,
    REG_MAG_STATUS_FLAGS, REG_MAX_BUS_VOLTAGE, REG_MAX_LOOP_JITTER_US, REG_MAX_POSITION_LIMIT,
    REG_MIN_BUS_VOLTAGE, REG_MIN_POSITION_LIMIT, REG_MODEL_NUMBER, REG_MODULATION_INDEX,
    REG_OPERATING_MODE, REG_POSITION_DEADBAND, REG_PRESENT_ACCELERATION, REG_PRESENT_BUS_CURRENT,
    REG_PRESENT_BUS_POWER, REG_PRESENT_BUS_VOLTAGE, REG_PRESENT_CURRENT, REG_PRESENT_POSITION,
    REG_PRESENT_TEMPERATURE, REG_PRESENT_TORQUE, REG_PRESENT_VELOCITY, REG_PRESENT_VOLTAGE,
    REG_SENSOR_CRC_ERRORS, REG_TEMPERATURE_LIMIT, REG_TOPOLOGY_PRESET, REG_TORQUE_ENABLE,
    REG_TOTAL_OPERATING_HOURS, REG_TOTAL_REVOLUTIONS, REG_TRACKING_ERROR, REG_TRAJECTORY_STATUS,
    REG_VELOCITY_LIMIT, REG_VOLTAGE_LIMIT, REG_WATCHDOG_TIME_LEFT_MS, REG_WATCHDOG_TIMEOUT_MS,
};

// ---------------------------------------------------------------------------
// System & Identity (`0x00..0x5F`)
// ---------------------------------------------------------------------------
pub const REG_PROTOCOL_VERSION: u16 = 0x03;
pub const REG_NODE_ID: u16 = 0x06;
pub const REG_CMD_REBOOT_BOOTLOADER: u16 = 0x0B;
pub const REG_CMD_RUN_CALIBRATION: u16 = 0x0C;
pub const REG_BOARD_NODE_ID: u16 = 0x10;
pub const REG_BOARD_NAME: u16 = 0x11;
pub const REG_CALIBRATION_VOLTAGE: u16 = 0x24;
pub const REG_CALIBRATION_VALID: u16 = 0x25;
pub const REG_KP_VELOCITY: u16 = 0x48;

// Runtime sensor & PWM configuration (`0x54..0x5F`)
pub const REG_SENSOR_BUS_FREQ_HZ: u16 = 0x54;
pub const REG_SENSOR_RANGE: u16 = 0x58;
pub const REG_SENSOR_AVERAGING: u16 = 0x59;
pub const REG_SENSOR_CRC_ENABLE: u16 = 0x5A;
pub const REG_PWM_FREQUENCY_HZ: u16 = 0x5C;

// ---------------------------------------------------------------------------
// Motor Bank 0..3 (`0x60..0xDF`, 32-byte stride)
// ---------------------------------------------------------------------------
pub const REG_MOTOR0_BASE: u16 = 0x60;
pub const REG_MOTOR1_BASE: u16 = 0x80;
pub const REG_MOTOR2_BASE: u16 = 0xA0;
pub const REG_MOTOR3_BASE: u16 = 0xC0;

pub const REG_MOTOR0_POLE_PAIRS: u16 = REG_MOTOR0_BASE; // 0x60 (u16)
pub const REG_MOTOR0_PHASE_RESISTANCE: u16 = REG_MOTOR0_BASE + 0x02; // 0x62 (f32)
pub const REG_MOTOR0_PHASE_INDUCTANCE: u16 = REG_MOTOR0_BASE + 0x06; // 0x66 (f32)
pub const REG_MOTOR0_KV_RATING: u16 = REG_MOTOR0_BASE + 0x0A; // 0x6A (f32)
pub const REG_MOTOR0_ZERO_ELECTRIC_ANGLE: u16 = REG_MOTOR0_BASE + 0x0E; // 0x6E (f32)
pub const REG_MOTOR0_SENSOR_DIRECTION: u16 = REG_MOTOR0_BASE + 0x12; // 0x72 (i8/u8)
pub const REG_MOTOR0_SENSOR_TYPE: u16 = REG_MOTOR0_BASE + 0x13; // 0x73 (u8)
pub const REG_MOTOR0_VOLTAGE_ALIGN: u16 = REG_MOTOR0_BASE + 0x14; // 0x74 (f32)
pub const REG_MOTOR0_HOMING_OFFSET: u16 = REG_MOTOR0_BASE + 0x18; // 0x78 (f32)
pub const REG_MOTOR0_CURRENT_OFFSET_A: u16 = REG_MOTOR0_BASE + 0x1C; // 0x7C (f32)

// ---------------------------------------------------------------------------
// Kinematics, PID Gains & Flash Commands (`0xE0..0x12F`)
// Canonical offsets from `barefoc-core/src/control_table.rs`
// ---------------------------------------------------------------------------
pub const REG_SECONDARY_ID: u16 = 0xE1;
pub const REG_COUPLING_MASK: u16 = 0xE3;
pub const REG_HOMING_OFFSET: u16 = 0xE4;

pub const REG_POS_P_GAIN: u16 = 0x10C;
pub const REG_POS_I_GAIN: u16 = 0x110;
pub const REG_POS_D_GAIN: u16 = 0x114;
pub const REG_VEL_P_GAIN: u16 = 0x118;
pub const REG_VEL_I_GAIN: u16 = 0x11C;
pub const REG_VEL_D_GAIN: u16 = 0x11C; // Aliased in barefoc-core control_table.rs

pub const REG_LED: u16 = 0x120;
pub const REG_STATUS_RETURN_LEVEL: u16 = 0x121;
pub const REG_REBOOT_CMD: u16 = 0x122;
pub const REG_SAVE_CONFIG_CMD: u16 = 0x123;
pub const REG_PROFILE_VELOCITY: u16 = 0x124;
pub const REG_PROFILE_ACCELERATION: u16 = 0x128;

// ---------------------------------------------------------------------------
// Live Telemetry & Thermal Channels (`0x158..0x17F`)
// ---------------------------------------------------------------------------
pub const REG_FILTERED_CURRENT: u16 = 0x158;
pub const REG_TRAJECTORY_POSITION: u16 = 0x15C;
pub const REG_MOVING: u16 = 0x160;
pub const REG_MULTI_TURN_REVOLUTIONS: u16 = 0x162;
pub const REG_MULTI_TURN_ANGLE: u16 = 0x166;

pub const REG_PRESENT_TEMP_MOSFET: u16 = REG_PRESENT_TEMPERATURE; // 0x142
pub const REG_PRESENT_TEMP_MCU: u16 = 0x16A;
pub const REG_PRESENT_TEMP_MOTOR: u16 = 0x16E;
pub const REG_TEMP_LIMIT_MOSFET: u16 = REG_TEMPERATURE_LIMIT; // 0x100
pub const REG_TEMP_LIMIT_MCU: u16 = 0x172;
pub const REG_TEMP_LIMIT_MOTOR: u16 = 0x176;

// ---------------------------------------------------------------------------
// MultiBus Extended Registers (`barefoc-multibus/src/profile.rs`)
// ---------------------------------------------------------------------------
pub const REG_SENSOR_MAP: u16 = 0x238;
pub const REG_SUPPORTED_SENSORS: u16 = 0x23C;

/// Returns `(register_name, description)` for any byte address in the canonical
/// 512-byte control table (plus MultiBus extended offsets).
pub fn describe_register(addr: u16) -> (&'static str, &'static str) {
    match addr {
        0x00..=0x01 => ("REG_MODEL_NUMBER", "u16 read-only model ID"),
        0x02 => ("REG_FIRMWARE_VERSION", "u8 firmware version"),
        0x03 => ("REG_PROTOCOL_VERSION", "u8 protocol version"),
        0x04..=0x0F => ("REG_HARDWARE_UID", "12B silicon UID"),
        0x10 => ("REG_BOARD_NODE_ID", "u8 bus node address"),
        0x11..=0x1F => ("REG_BOARD_NAME", "ASCII board identifier"),
        0x24 => ("REG_CALIBRATION_VOLTAGE", "f32/u8 calibration voltage"),
        0x25 => ("REG_CALIBRATION_VALID", "u8 calibration valid flag"),
        0x54..=0x57 => ("REG_SENSOR_BUS_FREQ_HZ", "u32 sensor SPI/I2C bus frequency (Hz)"),
        0x58 => ("REG_SENSOR_RANGE", "u8 sensor full-scale range"),
        0x59 => ("REG_SENSOR_AVERAGING", "u8 sensor oversampling/averaging"),
        0x5A => ("REG_SENSOR_CRC_ENABLE", "u8 sensor CRC check enable"),
        0x5C..=0x5F => ("REG_PWM_FREQUENCY_HZ", "u32 inverter PWM frequency (Hz)"),
        0x60..=0x61 => ("REG_MOTOR0_POLE_PAIRS", "u16 motor pole pairs"),
        0x62..=0x65 => ("REG_MOTOR0_PHASE_RESISTANCE", "f32 phase resistance (Ohm)"),
        0x66..=0x69 => ("REG_MOTOR0_PHASE_INDUCTANCE", "f32 phase inductance (H)"),
        0x6A..=0x6D => ("REG_MOTOR0_KV_RATING", "f32 motor KV rating"),
        0x6E..=0x71 => ("REG_MOTOR0_ZERO_ELECTRIC_ANGLE", "f32 electrical zero offset (rad)"),
        0x72 => ("REG_MOTOR0_SENSOR_DIRECTION", "i8 sensor polarity (+1/-1)"),
        0x73 => ("REG_MOTOR0_SENSOR_TYPE", "u8 active sensor driver enum"),
        0x74..=0x77 => ("REG_MOTOR0_VOLTAGE_ALIGN", "f32 alignment voltage (V)"),
        0x78..=0x7B => ("REG_MOTOR0_HOMING_OFFSET", "f32 mechanical homing offset (rad)"),
        0x7C..=0x7F => ("REG_MOTOR0_CURRENT_OFFSET_A", "f32 ADC phase A zero offset"),
        0x80..=0xDF => ("REG_MOTOR_BANK_1_3", "Motor banks 1..3 configuration"),
        0xE1 => ("REG_SECONDARY_ID", "u8 secondary bus alias ID"),
        0xE2 => ("REG_TOPOLOGY_PRESET", "u8 kinematics topology preset"),
        0xE3 => ("REG_COUPLING_MASK", "u8 differential coupling bitmask"),
        0xE4..=0xE7 => ("REG_HOMING_OFFSET", "f32 joint homing offset (rad)"),
        0xE8..=0xEB => ("REG_CURRENT_LIMIT", "f32 max current limit (A)"),
        0xEC..=0xEF => ("REG_ACCELERATION_LIMIT", "f32 max acceleration limit (rad/s^2)"),
        0xF0..=0xF3 => ("REG_VELOCITY_LIMIT", "f32 max velocity limit (rad/s)"),
        0xF4..=0xF7 => ("REG_MIN_POSITION_LIMIT", "f32 min software travel limit (rad)"),
        0xF8..=0xFB => ("REG_MAX_POSITION_LIMIT", "f32 max software travel limit (rad)"),
        0xFC..=0xFF => ("REG_VOLTAGE_LIMIT", "f32 max drive voltage limit (V)"),
        0x100..=0x103 => ("REG_TEMPERATURE_LIMIT", "f32 MOSFET thermal limit (deg C)"),
        0x104..=0x107 => ("REG_MIN_BUS_VOLTAGE", "f32 undervoltage cutoff (V)"),
        0x108..=0x10B => ("REG_MAX_BUS_VOLTAGE", "f32 overvoltage cutoff (V)"),
        0x10C..=0x10F => ("REG_POS_P_GAIN", "f32 position loop Kp"),
        0x110..=0x113 => ("REG_POS_I_GAIN", "f32 position loop Ki"),
        0x114..=0x117 => ("REG_POS_D_GAIN", "f32 position loop Kd"),
        0x118..=0x11B => ("REG_VEL_P_GAIN", "f32 velocity loop Kp"),
        0x11C..=0x11F => ("REG_VEL_I_GAIN", "f32 velocity loop Ki"),
        0x120 => ("REG_LED", "u8 status LED control"),
        0x121 => ("REG_STATUS_RETURN_LEVEL", "u8 response return level"),
        0x122 => ("REG_REBOOT_CMD", "u8 reboot command (0xF0=Bootloader)"),
        0x123 => ("REG_SAVE_CONFIG_CMD", "u8 NVM persistence command (0x55=Save)"),
        0x124..=0x127 => ("REG_PROFILE_VELOCITY", "f32 trapezoidal profile velocity (rad/s)"),
        0x128..=0x12B => ("REG_PROFILE_ACCELERATION", "f32 trapezoidal profile acceleration (rad/s^2)"),
        0x12C => ("REG_TORQUE_ENABLE", "u8 bridge enable (0=coast, 1=armed)"),
        0x12D => ("REG_OPERATING_MODE", "u8 OperatingMode (0=torque..7=open_angle)"),
        0x130..=0x133 => ("REG_GOAL_POSITION", "f32 target position (rad)"),
        0x134..=0x137 => ("REG_GOAL_VELOCITY", "f32 target velocity (rad/s)"),
        0x138..=0x13B => ("REG_GOAL_CURRENT", "f32 target current / torque (A)"),
        0x13C..=0x13F => ("REG_GOAL_VOLTAGE", "f32 target phase voltage (V)"),
        0x140..=0x141 => ("REG_HARDWARE_ERROR_STATUS", "u16 fault bitfield"),
        0x142..=0x143 => ("REG_PRESENT_TEMPERATURE", "u16 MOSFET temperature (deg C)"),
        0x144..=0x147 => ("REG_PRESENT_POSITION", "f32 measured position (rad)"),
        0x148..=0x14B => ("REG_PRESENT_VELOCITY", "f32 measured velocity (rad/s)"),
        0x14C..=0x14F => ("REG_PRESENT_CURRENT", "f32 measured current (A)"),
        0x150..=0x153 => ("REG_PRESENT_VOLTAGE", "f32 applied phase voltage (V)"),
        0x154..=0x157 => ("REG_PRESENT_BUS_VOLTAGE", "f32 DC supply bus voltage (V)"),
        0x158..=0x15B => ("REG_FILTERED_CURRENT", "f32 LPF current (A)"),
        0x15C..=0x15F => ("REG_TRAJECTORY_POSITION", "f32 active trajectory setpoint (rad)"),
        0x160 => ("REG_MOVING", "u8 motion in progress flag"),
        0x162..=0x165 => ("REG_MULTI_TURN_REVOLUTIONS", "i32 full shaft turns"),
        0x166..=0x169 => ("REG_MULTI_TURN_ANGLE", "f32 continuous multi-turn angle (rad)"),
        0x16A..=0x16D => ("REG_PRESENT_TEMP_MCU", "f32 MCU silicon temperature (deg C)"),
        0x16E..=0x171 => ("REG_PRESENT_TEMP_MOTOR", "f32 motor winding temperature (deg C)"),
        0x172..=0x175 => ("REG_TEMP_LIMIT_MCU", "f32 MCU thermal limit (deg C)"),
        0x176..=0x179 => ("REG_TEMP_LIMIT_MOTOR", "f32 motor thermal limit (deg C)"),
        0x180..=0x183 => ("REG_PRESENT_BUS_CURRENT", "f32 DC bus current (A)"),
        0x184..=0x187 => ("REG_PRESENT_BUS_POWER", "f32 DC bus power (W)"),
        0x188..=0x18B => ("REG_ACCUMULATED_ENERGY", "f32 integrated energy (Wh)"),
        0x18C..=0x18F => ("REG_FOC_IQ_MEASURED", "f32 FOC quadrature current Iq (A)"),
        0x190..=0x193 => ("REG_FOC_ID_MEASURED", "f32 FOC direct current Id (A)"),
        0x194..=0x197 => ("REG_MODULATION_INDEX", "f32 SVPWM modulation index"),
        0x198 => ("REG_BRAKE_CHOPPER_DUTY", "u8 brake chopper duty (%)"),
        0x19C..=0x19F => ("REG_PRESENT_TORQUE", "f32 estimated shaft torque (Nm)"),
        0x1A0..=0x1A3 => ("REG_PRESENT_ACCELERATION", "f32 shaft acceleration (rad/s^2)"),
        0x1A4..=0x1A7 => ("REG_TRACKING_ERROR", "f32 goal-present position error (rad)"),
        0x1A8..=0x1AB => ("REG_GEAR_DEFLECTION", "f32 dual-encoder gear deflection (rad)"),
        0x1AC..=0x1AF => ("REG_GOAL_TORQUE_FF", "f32 torque feedforward (Nm)"),
        0x1B0..=0x1B3 => ("REG_IMPEDANCE_KP", "f32 impedance stiffness / Iq Kp"),
        0x1B4..=0x1B7 => ("REG_IMPEDANCE_KD", "f32 impedance damping / Iq Ki"),
        0x1B8..=0x1BB => ("REG_MAG_FIELD_MAGNITUDE", "f32 magnetic field magnitude (mT)"),
        0x1BC => ("REG_MAG_STATUS_FLAGS", "u8 magnetic sensor status"),
        0x1BE..=0x1BF => ("REG_SENSOR_CRC_ERRORS", "u16 sensor CRC error counter"),
        0x1C0..=0x1C1 => ("REG_WATCHDOG_TIMEOUT_MS", "u16 host bus watchdog timeout (ms)"),
        0x1C2..=0x1C3 => ("REG_WATCHDOG_TIME_LEFT_MS", "u16 watchdog remaining (ms)"),
        0x1C4 => ("REG_TRAJECTORY_STATUS", "u8 trajectory planner status"),
        0x1C8..=0x1CB => ("REG_IN_POSITION_BAND", "f32 in-position band (rad)"),
        0x1CC..=0x1CF => ("REG_POSITION_DEADBAND", "f32 position deadband (rad)"),
        0x1D0..=0x1D1 => ("REG_LOOP_TIME_US", "u16 FOC loop execution time (us)"),
        0x1D2..=0x1D3 => ("REG_MAX_LOOP_JITTER_US", "u16 max FOC loop jitter (us)"),
        0x1D4 => ("REG_CPU_LOAD_PCT", "u8 RTOS CPU load (%)"),
        0x1D8..=0x1DB => ("REG_HARDWARE_ERROR_STATUS_EXT", "u32 extended fault flags"),
        0x1DC..=0x1DF => ("REG_TOTAL_OPERATING_HOURS", "f32 lifetime operating hours"),
        0x1E0..=0x1E7 => ("REG_TOTAL_REVOLUTIONS", "f64 lifetime shaft revolutions"),
        0x1E8..=0x1F7 => ("REG_FAULT_HISTORY", "16B fault history FIFO"),
        0x1F8..=0x1FB => ("REG_HARDWARE_CAPABILITIES", "u32 equipped peripheral capability mask"),
        REG_SENSOR_MAP..=0x23B => ("REG_SENSOR_MAP", "4B runtime sensor-to-motor slot map"),
        REG_SUPPORTED_SENSORS..=0x23D => ("REG_SUPPORTED_SENSORS", "u16 compiled AnySensor capability bitmask"),
        _ => ("RESERVED", "Unmapped / reserved byte"),
    }
}

/// Returns true if `addr` is the start byte of a canonical named register.
pub fn is_known_register(addr: u16) -> bool {
    matches!(
        addr,
        0x00 | 0x02 | 0x03 | 0x04 | 0x10 | 0x54 | 0x58 | 0x59 | 0x5A | 0x5C | 0x60 | 0x62
            | 0x66 | 0x6A | 0x6E | 0x72 | 0x73 | 0x74 | 0xE2 | 0xE8 | 0xEC | 0xF0 | 0xF4 | 0xF8
            | 0xFC | 0x100 | 0x10C | 0x110 | 0x114 | 0x118 | 0x11C | 0x120 | 0x122 | 0x123
            | 0x124 | 0x128 | 0x12C | 0x12D | 0x130 | 0x134 | 0x138 | 0x13C | 0x140 | 0x142
            | 0x144 | 0x148 | 0x14C | 0x150 | 0x154 | 0x16A | 0x16E | 0x172 | 0x176 | 0x180
            | 0x184 | 0x188 | 0x18C | 0x190 | 0x194 | 0x198 | 0x19C | 0x1B0 | 0x1B4 | 0x1B8
            | 0x1BC | 0x1BE | 0x1C0 | 0x1D0 | 0x1D4 | 0x1F8 | 0x238 | 0x23C
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn canonical_register_offsets_align_with_core() {
        assert_eq!(REG_SENSOR_BUS_FREQ_HZ, 0x54);
        assert_eq!(REG_SENSOR_RANGE, 0x58);
        assert_eq!(REG_SENSOR_AVERAGING, 0x59);
        assert_eq!(REG_SENSOR_CRC_ENABLE, 0x5A);
        assert_eq!(REG_PWM_FREQUENCY_HZ, 0x5C);
        assert_eq!(REG_MOTOR0_ZERO_ELECTRIC_ANGLE, 0x6E);
        assert_eq!(REG_MOTOR0_SENSOR_DIRECTION, 0x72);
        assert_eq!(REG_REBOOT_CMD, 0x122);
        assert_eq!(REG_SAVE_CONFIG_CMD, 0x123);
        assert_eq!(REG_PROFILE_VELOCITY, 0x124);
        assert_eq!(REG_PROFILE_ACCELERATION, 0x128);
        assert_eq!(REG_TORQUE_ENABLE, 0x12C);
        assert_eq!(REG_OPERATING_MODE, 0x12D);
        assert_eq!(REG_PRESENT_TEMP_MCU, 0x16A);
        assert_eq!(REG_PRESENT_TEMP_MOTOR, 0x16E);
        assert_eq!(REG_TEMP_LIMIT_MCU, 0x172);
        assert_eq!(REG_TEMP_LIMIT_MOTOR, 0x176);
        assert_eq!(REG_FOC_IQ_MEASURED, 0x18C);
        assert_eq!(REG_FOC_ID_MEASURED, 0x190);
        assert_eq!(REG_PRESENT_TORQUE, 0x19C);
        assert_eq!(REG_HARDWARE_CAPABILITIES, 0x1F8);
        assert_eq!(REG_SENSOR_MAP, 0x238);
        assert_eq!(REG_SUPPORTED_SENSORS, 0x23C);
    }
}
