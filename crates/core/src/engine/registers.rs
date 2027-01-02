//! Canonical BareFOC control-table register map for `bareConfig`.
//!
//! Re-exports `barefoc_registers` so `barefoc-core`, `barefoc-master`, and
//! `bareConfig` share a single source of truth without address drift.

pub use barefoc_registers::bus::*;
pub use barefoc_registers::{
    burst_block_motor, decode_driver_capable_motor_mask, decode_scan_freq_hz,
    decode_slot_supported_mask, encode_driver_capable_motor_mask, encode_scan_freq_hz,
    encode_slot_supported_mask, error_flags, pack_scan_byte2, reg_adrc_b0, reg_adrc_joint_base,
    reg_adrc_limit, reg_adrc_omega_c, reg_adrc_omega_o, reg_driver_capable_motor_mask,
    reg_driver_half_bridge_count, reg_motor_type, reg_outer_controller_mode, reg_scan_sensor,
    reg_sensor_bus_addr, reg_sensor_supported_mask, reg_sensor_type, unpack_scan_byte2, BurstBlock,
    BURST_BLOCK_LIMITS_GAINS, BURST_BLOCK_MOTOR_BANK, BURST_BLOCK_SENSOR_BUS, CommandBlock,
    MotorType, OperatingMode, OuterControllerMode, SensorStatus, SensorTransport, SensorType,
    BROADCAST_ID, CAP_BRAKE_CHOPPER, DEFAULT_ADRC_B0, DEFAULT_ADRC_LIMIT, DEFAULT_ADRC_OMEGA_C,
    DEFAULT_ADRC_OMEGA_O,
    CAP_CURRENT_SENSE, CAP_DUAL_ENCODER, CAP_MAGNETIC_DIAGNOSTICS, CAP_POWER_TELEMETRY,
    CAP_RTOS_PROFILING, CAP_TEMPERATURE, CAP_WATCHDOG, CMD_APPLY_CONFIG, CMD_SAVE_CONFIG,
    CMD_SCAN_SENSORS, COMMAND_BLOCK_LEN, CONTROL_TABLE_SIZE, DXL2_HEADER,
    ERR_EXT_BUS_WATCHDOG, ERR_EXT_MAGNET_FAULT, ERR_EXT_PHASE_OPEN, ERR_EXT_SENSOR_LOSS,
    ERR_EXT_STALL_DETECTED, INST_ACTION, INST_PING, INST_READ, INST_SYNC_WRITE, INST_WRITE,
    MAX_JOINTS, MOTOR_MASK_LOCKED_BIT, OUTER_CONTROLLER_ADRC, OUTER_CONTROLLER_PID,
    RUNTIME_PROFILE_BURST_BLOCKS, SCAN_FLAG_LIVE, SCAN_FLAG_MASK, SCAN_FLAG_SHIFT,
    SCAN_FLAG_UNRESPONSIVE, SCAN_FLAG_ZERO_FIELD, SCAN_FREQ_CODE_MASK, SCAN_SENSOR_RECORD_SIZE,
    SCAN_SENSOR_SLOTS, SENSOR_MASK_LOCKED_BIT,
};

// ---------------------------------------------------------------------------
// MultiBus `RegisterId::aligned_offset()` wire addresses served over I2C / I3C
// by `barefoc-multibus::RegMap` (source: `barefoc-drivers/src/comms/registers.rs`).
// ---------------------------------------------------------------------------
pub const MB_STATUS: u16 = 0x0000;
pub const MB_TARGET: u16 = 0x0004;
pub const MB_ENABLE_ALL: u16 = 0x0008;
pub const MB_ENABLE: u16 = 0x000C;
pub const MB_CONTROL_MODE: u16 = 0x0010;
pub const MB_TORQUE_MODE: u16 = 0x0014;
pub const MB_MODULATION_MODE: u16 = 0x0018;
pub const MB_ANGLE: u16 = 0x001C;
pub const MB_VELOCITY: u16 = 0x0028;
pub const MB_SENSOR_ANGLE: u16 = 0x002C;
pub const MB_CURRENT_Q: u16 = 0x0068;
pub const MB_CURRENT_D: u16 = 0x006C;
pub const MB_VEL_PID_P: u16 = 0x008C;
pub const MB_VEL_PID_I: u16 = 0x0090;
pub const MB_VEL_PID_D: u16 = 0x0094;
pub const MB_ANG_PID_P: u16 = 0x00A4;
pub const MB_ANG_PID_I: u16 = 0x00A8;
pub const MB_ANG_PID_D: u16 = 0x00AC;
pub const MB_CUR_Q_PID_P: u16 = 0x00BC;
pub const MB_CUR_Q_PID_I: u16 = 0x00C0;
pub const MB_VOLTAGE_LIMIT: u16 = 0x00EC;
pub const MB_CURRENT_LIMIT: u16 = 0x00F0;
pub const MB_VELOCITY_LIMIT: u16 = 0x00F4;
pub const MB_PWM_FREQUENCY: u16 = 0x00FC;
pub const MB_VOLTAGE_SENSOR_ALIGN: u16 = 0x0104;
pub const MB_MIN_POSITION_LIMIT: u16 = 0x0108;
pub const MB_MAX_POSITION_LIMIT: u16 = 0x010C;
pub const MB_HARDWARE_ERROR_STATUS: u16 = 0x0114;
pub const MB_PRESENT_BUS_VOLTAGE: u16 = 0x0118;
pub const MB_PRESENT_TEMPERATURE: u16 = 0x011C;
pub const MB_ZERO_ELECTRIC_ANGLE: u16 = 0x0124;
pub const MB_SENSOR_DIRECTION: u16 = 0x0128;
pub const MB_ZERO_OFFSET: u16 = 0x012C;
pub const MB_POLE_PAIRS: u16 = 0x0130;
pub const MB_PHASE_RESISTANCE: u16 = 0x0134;
pub const MB_KV: u16 = 0x0138;
pub const MB_INDUCTANCE: u16 = 0x013C;
pub const MB_MOTOR_SELECT: u16 = 0x0158;
pub const MB_NUM_MOTORS: u16 = 0x015C;
pub const MB_SYS_TIME: u16 = 0x0160;
pub const MB_MOTOR_ADDRESS: u16 = 0x0164;
pub const MB_GEAR_RATIO: u16 = 0x016C;
pub const MB_JOINT_TARGET_ALPHA: u16 = 0x0184;
pub const MB_JOINT_TARGET_BETA: u16 = 0x0188;
pub const MB_JOINT_ANGLE_ALPHA: u16 = 0x018C;
pub const MB_JOINT_ANGLE_BETA: u16 = 0x0190;
pub const MB_CALIB_STATE: u16 = 0x01A0;
pub const MB_CALIB_PROGRESS: u16 = 0x01A4;
pub const MB_CALIB_COMMAND: u16 = 0x0208;
pub const MB_CALIB_PROBE_LIMIT: u16 = 0x020C;
pub const MB_CALIB_SWEEP_VEL: u16 = 0x0210;
pub const MB_CALIB_STALL_THRESH: u16 = 0x0214;
pub const MB_SENSOR_BUS_FREQ_HZ: u16 = 0x021C;
pub const MB_SENSOR_RANGE: u16 = 0x0220;
pub const MB_SENSOR_AVERAGING: u16 = 0x0224;
pub const MB_SENSOR_CRC_ENABLE: u16 = 0x0228;
pub const MB_SENSOR0_TYPE: u16 = 0x0248;
pub const MB_SENSOR0_BUS_ADDR: u16 = 0x0258;
pub const MB_CMD_SCAN_SENSORS: u16 = 0x0268;
pub const MB_SCAN_SENSOR_COUNT: u16 = 0x026C;
pub const MB_SCAN_SENSOR0: u16 = 0x0270;
pub const MB_BOUNDARY_ENABLED: u16 = 0x0290;
pub const MB_HOMING_MODE: u16 = 0x0294;
pub const MB_BOUNDARY_CENTER_ALPHA: u16 = 0x0298;
pub const MB_BOUNDARY_CENTER_BETA: u16 = 0x029C;
pub const MB_BOUNDARY_MARGIN: u16 = 0x02A0;
pub const MB_BOUNDARY_RAY_INDEX: u16 = 0x02A4;
pub const MB_BOUNDARY_RAY_RADIUS: u16 = 0x02A8;
pub const MB_CALIB_2D_RAY_PROGRESS: u16 = 0x02AC;
pub const MB_BOARD_NAME: u16 = 0x0328;
pub const MB_JOINT0_NAME: u16 = 0x0338;
pub const MB_JOINT1_NAME: u16 = 0x0344;
pub const MB_JOINT2_NAME: u16 = 0x0350;
pub const MB_JOINT3_NAME: u16 = 0x035C;
/// Pinned 4-byte per-slot TMAG5273 CORDIC angle plane (`[S0, S1, S2, S3]`: `0=XY`, `1=YZ`, `2=XZ`).
pub const MB_SENSOR_ANGLE_PLANES: u16 = 0x0368;
pub const MB_SENSOR0_ANGLE_PLANE: u16 = 0x0368;
pub const MB_SENSOR1_ANGLE_PLANE: u16 = 0x0369;
pub const MB_SENSOR2_ANGLE_PLANE: u16 = 0x036A;
pub const MB_SENSOR3_ANGLE_PLANE: u16 = 0x036B;
/// Pinned 4-byte per-slot TMAG5273 magnetic measurement range (`[S0, S1, S2, S3]`:
/// bit 0 = `Z_RANGE`, bit 1 = `X_Y_RANGE`; `0`=Low high-sensitivity, `1`=High wide-range; default `0x03`).
pub const MB_SENSOR_MAG_RANGES: u16 = 0x036C;
pub const MB_SENSOR0_MAG_RANGE: u16 = 0x036C;
pub const MB_SENSOR1_MAG_RANGE: u16 = 0x036D;
pub const MB_SENSOR2_MAG_RANGE: u16 = 0x036E;
pub const MB_SENSOR3_MAG_RANGE: u16 = 0x036F;
/// Pinned 4-byte per-motor disable mode (`[M0, M1, M2, M3]`: `0` = Coast / Hi-Z, `1` = Brake / slow-decay short-brake).
pub const MB_DISABLE_MODES: u16 = 0x03F0;
pub const MB_SAVE_CONFIG: u16 = 0x0370;
pub const MB_COUPLING_MASK: u16 = 0x0374;
pub const MB_SENSOR_MAP: u16 = 0x0378;
pub const MB_MAG_X: u16 = 0x0380;
pub const MB_MAG_Y: u16 = 0x0384;
pub const MB_MAG_Z: u16 = 0x0388;
pub const MB_MAG_NORM: u16 = 0x038C;
pub const MB_MAG_SLOT0: u16 = 0x0380;
pub const MB_MAG_SLOT1: u16 = 0x0390;
pub const MB_MAG_SLOT2: u16 = 0x03A0;
pub const MB_MAG_SLOT3: u16 = 0x03B0;
/// 1D Sensor Linearization LUT extension registers (`0x03C0..=0x03CF`, operates on `MB_MOTOR_SELECT`).
pub const MB_SENSOR_LUT_CTRL: u16 = 0x03C0;
pub const MB_SENSOR_LUT_FLAGS: u16 = 0x03C1;
pub const MB_SENSOR_LUT_LEN: u16 = 0x03C2;
pub const MB_SENSOR_LUT_INDEX: u16 = 0x03C3;
pub const MB_SENSOR_LUT_RAW: u16 = 0x03C4;
pub const MB_SENSOR_LUT_MECH: u16 = 0x03C8;
/// Unlinearized raw sensor angle (rad) before LUT and `zero_offset`.
pub const MB_RAW_ANGLE: u16 = 0x03CC;
/// App soft-reset command (`u8` RW, write `0xA5` to disarm motors, clear BareBoot
/// mailbox, and call `SCB::sys_reset()` straight back into the app). Self-clears to `0`.
pub const MB_REBOOT_APP: u16 = 0x03D0;
/// Downstream I2C sensor passthrough proxy registers (`0x03D4..=0x03E3`).
pub const MB_I2C_PROXY_CMD: u16 = 0x03D4;
pub const MB_I2C_PROXY_STATUS: u16 = 0x03D5;
pub const MB_I2C_PROXY_ADDR: u16 = 0x03D6;
pub const MB_I2C_PROXY_LEN: u16 = 0x03D7;
pub const MB_I2C_PROXY_REG: u16 = 0x03D8;
pub const MB_I2C_PROXY_DATA: u16 = 0x03DC;
/// Two-mode zero-position command (`u8` RW, operates on `MB_MOTOR_SELECT`, self-clears to `0`).
pub const MB_SET_ZERO_CMD: u16 = 0x03E4;
pub const CMD_SET_ZERO_NONE: u8 = 0;
pub const CMD_SET_ZERO_MANUAL: u8 = 1;
pub const CMD_SET_ZERO_MIDPOINT: u8 = 2;

/// Decodes a NUL-terminated ASCII board name from `MB_BOARD_NAME` (16 B) or
/// `REG_BOARD_NAME` (15 B). Returns `None` for erased flash (`0xFF`) or
/// non-printable bytes so callers never overwrite a valid tab label.
pub fn decode_ascii_board_name(bytes: &[u8]) -> Option<String> {
    if bytes.is_empty() {
        return None;
    }
    let end = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
    if end == 0 {
        return Some(String::new());
    }
    let slice = &bytes[..end];
    if !slice.iter().all(|&b| (0x20..=0x7E).contains(&b)) {
        return None;
    }
    Some(String::from_utf8_lossy(slice).trim().to_string())
}

/// Detect the dominant rotation plane from 3-axis magnetic flux samples `[Bx, By, Bz]` (mT)
/// by choosing the two axes with the largest `(max - min)` span (`0=XY`, `1=YZ`, `2=XZ`).
pub fn detect_dominant_plane(samples: &[[f32; 3]]) -> u8 {
    if samples.len() < 2 {
        return 0;
    }
    let mut min_v = samples[0];
    let mut max_v = samples[0];
    for s in &samples[1..] {
        for axis in 0..3 {
            let v = s[axis];
            if !v.is_finite() {
                continue;
            }
            if !min_v[axis].is_finite() || v < min_v[axis] {
                min_v[axis] = v;
            }
            if !max_v[axis].is_finite() || v > max_v[axis] {
                max_v[axis] = v;
            }
        }
    }
    let span = |axis: usize| -> f32 {
        if max_v[axis].is_finite() && min_v[axis].is_finite() {
            max_v[axis] - min_v[axis]
        } else {
            0.0
        }
    };
    let (sx, sy, sz) = (span(0), span(1), span(2));
    if sx <= sy && sx <= sz {
        1 // YZ
    } else if sy <= sx && sy <= sz {
        2 // XZ
    } else {
        0 // XY
    }
}

/// Motor-type options offered for a driver slot: the capable types in
/// `capable_motor_mask`, restricted to `None` only when the slot is locked
/// (a locked slot's type is fixed by its preset — no dropdown).
pub fn motor_type_options(capable_motor_mask: u16, runtime_configurable: bool) -> Vec<MotorType> {
    if !runtime_configurable {
        return MotorType::ALL
            .iter()
            .copied()
            .filter(|ty| capable_motor_mask & ty.bit() != 0)
            .collect();
    }
    let mut out = vec![MotorType::None];
    out.extend(
        MotorType::ALL
            .iter()
            .copied()
            .filter(|ty| *ty != MotorType::None && capable_motor_mask & ty.bit() != 0),
    );
    out
}

/// Display label for a motor type on a driver without per-phase shunts
/// (BLDC degrades to voltage / total-current mode; locked slots annotated).
pub fn motor_type_label(motor_type: MotorType, runtime_configurable: bool, has_per_phase_shunts: bool) -> String {
    let base = match motor_type {
        MotorType::None => "None",
        MotorType::Bldc => "BLDC",
        MotorType::Dc => "DC",
        MotorType::Stepper => "Stepper",
    };
    if !runtime_configurable {
        return format!("{base} (Locked)");
    }
    if motor_type == MotorType::Bldc && !has_per_phase_shunts {
        return "BLDC (Voltage / Total-Current Mode)".to_string();
    }
    base.to_string()
}

/// Half-bridge budget bar label, e.g.
/// `[Stepper (4)][DC (2)][DC (2)]  8 / 8 Half-Bridges Used`.
/// Mirrors the `ControlTable` budget rule (indexed slots claim nothing).
pub fn half_bridge_budget_label(motor_types: &[MotorType], half_bridge_counts: &[u8]) -> String {
    let (claimed, total) = bare_bsp::total_half_bridge_claim(motor_types, half_bridge_counts);
    let mut bar = String::new();
    for (i, ty) in motor_types.iter().enumerate() {
        if half_bridge_counts.get(i).copied().unwrap_or(0) > 0 && *ty != MotorType::None {
            bar.push_str(&format!(
                "[{} ({})]",
                match ty {
                    MotorType::Bldc => "BLDC",
                    MotorType::Dc => "DC",
                    MotorType::Stepper => "Stepper",
                    MotorType::None => "None",
                },
                ty.half_bridge_claim()
            ));
        }
    }
    format!("{bar}  {claimed} / {total} Half-Bridges Used")
}

/// Returns `(register_name, description)` for any byte offset in the MultiBus
/// register profile served over I2C / I3C / UART-MultiBus / Passthrough.
pub fn describe_multibus_register(addr: u16) -> (&'static str, &'static str) {
    match addr {
        0x0000..=0x0003 => ("MB_STATUS", "u32 RO status flags"),
        0x0004..=0x0007 => ("MB_TARGET", "f32 setpoint (rad / rad/s / A / V)"),
        0x0008..=0x000B => ("MB_ENABLE_ALL", "u8 0=Disable all, 1=Enable all"),
        0x000C..=0x000F => ("MB_ENABLE", "u8 0=Disable, 1=Enable motor"),
        0x0010..=0x0013 => ("MB_CONTROL_MODE", "u8 0=Torque, 1=Vel, 2=Angle, 3=OL"),
        0x0014..=0x0017 => ("MB_TORQUE_MODE", "u8 0=Voltage, 1=DC, 2=FOC"),
        0x0018..=0x001B => ("MB_MODULATION_MODE", "u8 PWM modulation mode"),
        0x001C..=0x001F => ("MB_ANGLE", "f32 RO rotor angle (rad)"),
        0x0028..=0x002B => ("MB_VELOCITY", "f32 RO velocity (rad/s)"),
        0x002C..=0x002F => ("MB_SENSOR_ANGLE", "f32 RO raw sensor angle (rad)"),
        0x0068..=0x006B => ("MB_CURRENT_Q", "f32 RO q-axis current (A)"),
        0x006C..=0x006F => ("MB_CURRENT_D", "f32 RO d-axis current (A)"),
        0x008C..=0x008F => ("MB_VEL_PID_P", "f32 velocity PID Kp"),
        0x0090..=0x0093 => ("MB_VEL_PID_I", "f32 velocity PID Ki"),
        0x0094..=0x0097 => ("MB_VEL_PID_D", "f32 velocity PID Kd"),
        0x00A4..=0x00A7 => ("MB_ANG_PID_P", "f32 angle PID Kp"),
        0x00A8..=0x00AB => ("MB_ANG_PID_I", "f32 angle PID Ki"),
        0x00AC..=0x00AF => ("MB_ANG_PID_D", "f32 angle PID Kd"),
        0x00BC..=0x00BF => ("MB_CUR_Q_PID_P", "f32 current Iq PID Kp"),
        0x00C0..=0x00C3 => ("MB_CUR_Q_PID_I", "f32 current Iq PID Ki"),
        0x00EC..=0x00EF => ("MB_VOLTAGE_LIMIT", "f32 voltage limit (V)"),
        0x00F0..=0x00F3 => ("MB_CURRENT_LIMIT", "f32 current limit (A)"),
        0x00F4..=0x00F7 => ("MB_VELOCITY_LIMIT", "f32 velocity limit (rad/s)"),
        0x00FC..=0x00FF => ("MB_PWM_FREQUENCY", "u32 inverter PWM frequency (Hz)"),
        0x0104..=0x0107 => ("MB_VOLTAGE_SENSOR_ALIGN", "f32 alignment voltage (V)"),
        0x0108..=0x010B => ("MB_MIN_POS_LIMIT", "f32 min angle limit (rad)"),
        0x010C..=0x010F => ("MB_MAX_POS_LIMIT", "f32 max angle limit (rad)"),
        0x0114..=0x0117 => ("MB_HW_ERROR", "u16 RO hardware error flags"),
        0x0118..=0x011B => ("MB_BUS_VOLTAGE", "f32 RO supply bus voltage (V)"),
        0x011C..=0x011F => ("MB_TEMPERATURE", "f32 RO MCU temperature (deg C)"),
        0x0124..=0x0127 => ("MB_ZERO_ELEC_ANG", "f32 zero electric angle (rad)"),
        0x0128..=0x012B => ("MB_SENSOR_DIR", "i8 sensor direction (1=CW, -1/0xFF=CCW)"),
        0x012C..=0x012F => ("MB_ZERO_OFFSET", "f32 zero angle offset (rad)"),
        0x0130..=0x0133 => ("MB_POLE_PAIRS", "u8 motor pole pairs"),
        0x0134..=0x0137 => ("MB_PHASE_RESISTANCE", "f32 phase resistance (Ohm)"),
        0x0138..=0x013B => ("MB_KV", "f32 motor KV rating"),
        0x013C..=0x013F => ("MB_INDUCTANCE", "f32 phase inductance (H)"),
        0x0158..=0x015B => ("MB_MOTOR_SELECT", "u8 active motor slot (0..3)"),
        0x015C..=0x015F => ("MB_NUM_MOTORS", "u8 RO motor slot count"),
        0x0160..=0x0163 => ("MB_SYS_TIME", "u32 RO system time"),
        0x0164..=0x0167 => ("MB_MOTOR_ADDR", "u8 node 7-bit I2C address"),
        0x016C..=0x016F => ("MB_GEAR_RATIO", "f32 output/motor gear ratio"),
        0x0184..=0x0187 => ("MB_JOINT_TARGET_ALPHA", "f32 joint alpha target (rad)"),
        0x0188..=0x018B => ("MB_JOINT_TARGET_BETA", "f32 joint beta target (rad)"),
        0x01A0..=0x01A3 => ("MB_CALIB_STATE", "u8 RO calibration state"),
        0x01A4..=0x01A7 => ("MB_CALIB_PROGRESS", "f32 RO calibration progress"),
        0x0208..=0x020B => ("MB_CALIB_CMD", "u8 write 1 to run alignment"),
        0x021C..=0x021F => ("MB_SENSOR_FREQ", "u32 sensor I2C clock (Hz)"),
        0x0220..=0x0223 => ("MB_SENSOR_RANGE", "u8 TMAG range (0=Low, 1=High)"),
        0x0224..=0x0227 => ("MB_SENSOR_AVG", "u8 averaging (0..5)"),
        0x0228..=0x022B => ("MB_SENSOR_CRC", "u8 0=Off, 1=CRC enabled"),
        0x0248..=0x024B => ("MB_SENSOR0_TYPE", "u8 slot 0 type (2=TMAG5273)"),
        0x024C..=0x024F => ("MB_SENSOR1_TYPE", "u8 slot 1 type (2=TMAG5273)"),
        0x0250..=0x0253 => ("MB_SENSOR2_TYPE", "u8 slot 2 type (2=TMAG5273)"),
        0x0254..=0x0257 => ("MB_SENSOR3_TYPE", "u8 slot 3 type (2=TMAG5273)"),
        0x0258..=0x025B => ("MB_SENSOR0_ADDR", "u8 slot 0 7-bit I2C addr"),
        0x025C..=0x025F => ("MB_SENSOR1_ADDR", "u8 slot 1 7-bit I2C addr"),
        0x0260..=0x0263 => ("MB_SENSOR2_ADDR", "u8 slot 2 7-bit I2C addr"),
        0x0264..=0x0267 => ("MB_SENSOR3_ADDR", "u8 slot 3 7-bit I2C addr"),
        0x0268..=0x026B => ("MB_CMD_SCAN", "u8 write 1 to scan I2C sensors"),
        0x026C..=0x026F => ("MB_SCAN_COUNT", "u8 RO detected sensor count"),
        0x0270..=0x0273 => ("MB_SCAN_S0", "4B RO [type, addr, kHz_lo, hi]"),
        0x0274..=0x0277 => ("MB_SCAN_S1", "4B RO [type, addr, kHz_lo, hi]"),
        0x0278..=0x027B => ("MB_SCAN_S2", "4B RO [type, addr, kHz_lo, hi]"),
        0x027C..=0x027F => ("MB_SCAN_S3", "4B RO [type, addr, kHz_lo, hi]"),
        0x0328..=0x0337 => ("MB_BOARD_NAME", "ASCII persistent board name (16B)"),
        0x0338..=0x0343 => ("MB_JOINT0_NAME", "ASCII joint 0 name (12B)"),
        0x0344..=0x034F => ("MB_JOINT1_NAME", "ASCII joint 1 name (12B)"),
        0x0350..=0x035B => ("MB_JOINT2_NAME", "ASCII joint 2 name (12B)"),
        0x035C..=0x0367 => ("MB_JOINT3_NAME", "ASCII joint 3 name (12B)"),
        0x0368..=0x036B => ("MB_SENSOR_ANGLE_PLANES", "4B per-slot TMAG plane (0=XY, 1=YZ, 2=XZ)"),
        0x036C..=0x036F => ("MB_SENSOR_MAG_RANGES", "4B per-slot TMAG range (b0=Z, b1=XY; 0=Low, 1=High)"),
        0x0370 => ("MB_SAVE_CONFIG", "u8 write 0x55 to save Flash"),
        0x0374 => ("MB_COUPLING_MASK", "u8 2-DOF coupling bitmask"),
        0x0378..=0x037B => ("MB_SENSOR_MAP", "4B motor->sensor slot map"),
        0x037C..=0x037F => ("MB_SCHEMA_HASH", "u32 RO MultiBus layout FNV-1a hash"),
        0x0380..=0x038F => ("MB_MAG_SLOT0", "f32[4] RO S0 [Bx, By, Bz, |B|] mT"),
        0x0390..=0x039F => ("MB_MAG_SLOT1", "f32[4] RO S1 [Bx, By, Bz, |B|] mT"),
        0x03A0..=0x03AF => ("MB_MAG_SLOT2", "f32[4] RO S2 [Bx, By, Bz, |B|] mT"),
        0x03B0..=0x03BF => ("MB_MAG_SLOT3", "f32[4] RO S3 [Bx, By, Bz, |B|] mT"),
        0x03C0 => ("MB_SENSOR_LUT_CTRL", "u8 RW 1=clear, 2=commit, 3=en, 4=dis, 5=wrap on, 6=wrap off"),
        0x03C1 => ("MB_SENSOR_LUT_FLAGS", "u8 RO bit0=enabled, bit1=wrap_2pi"),
        0x03C2 => ("MB_SENSOR_LUT_LEN", "u8 RO valid knot count (0..=16)"),
        0x03C3 => ("MB_SENSOR_LUT_INDEX", "u8 RW knot index selector (0..=15)"),
        0x03C4..=0x03C7 => ("MB_SENSOR_LUT_RAW", "f32 RW raw sensor angle (rad) for knot INDEX"),
        0x03C8..=0x03CB => ("MB_SENSOR_LUT_MECH", "f32 RW true mechanical angle (rad) for knot INDEX"),
        0x03CC..=0x03CF => ("MB_RAW_ANGLE", "f32 RO unlinearized raw angle (rad) before LUT & zero_offset"),
        0x03D0 => ("MB_REBOOT_APP", "u8 RW write 0xA5 to soft-reset straight back into app"),
        0x03D4 => ("MB_I2C_PROXY_CMD", "u8 RW 0=none, 1=transfer(write_read), 2=write, 3=read (self-clears)"),
        0x03D5 => ("MB_I2C_PROXY_STATUS", "u8 RO 0=ok, 1=busy, 2=bus_err/NACK, 3=unsupported_bus, 4=motors_armed"),
        0x03D6 => ("MB_I2C_PROXY_ADDR", "u8 RW 7-bit downstream I2C address (0x08..=0x7F)"),
        0x03D7 => ("MB_I2C_PROXY_LEN", "u8 RW transfer payload length (0..=8)"),
        0x03D8 => ("MB_I2C_PROXY_REG", "u8 RW sensor register byte (for write_read / register write)"),
        0x03DC..=0x03E3 => ("MB_I2C_PROXY_DATA", "u8[8] RW TX bytes on write; RX bytes after read"),
        0x03E4 => ("MB_SET_ZERO_CMD", "u8 RW 0=none, 1=manual zero here, 2=center between limits (self-clears)"),
        0x03F0..=0x03F3 => ("MB_DISABLE_MODES", "4B RW per-motor disable mode (0=Coast/Hi-Z, 1=Brake/slow-decay)"),
        _ => ("MB_RESERVED", "Unmapped / reserved MultiBus offset"),
    }
}

/// Returns `(register_name, description)` for any byte address in the canonical
/// 512-byte control table (plus MultiBus extended offsets).
pub fn describe_register(addr: u16) -> (&'static str, &'static str) {
    match addr {
        0x00..=0x01 => ("REG_MODEL_NUMBER", "u16 read-only model ID"),
        0x02 => ("REG_FIRMWARE_VERSION", "u8 firmware version"),
        0x03 => ("REG_PROTOCOL_VERSION", "u8 protocol version"),
        0x04..=0x05 => ("RESERVED", "Reserved"),
        0x06 => ("REG_NODE_ID", "u8 bus node address"),
        0x07..=0x0A => ("RESERVED", "Reserved"),
        0x0B => ("REG_CMD_REBOOT_BOOTLOADER", "u8 warm reset to BareBoot"),
        0x0C => ("REG_CMD_RUN_CALIBRATION", "u8 trigger guided calibration"),
        0x0D => ("REG_CMD_SCAN_SENSORS", "u8 trigger on-demand sensor bus scan"),
        0x0E..=0x0F => ("RESERVED", "Reserved"),
        0x10 => ("REG_BOARD_NODE_ID", "u8 bus node address"),
        0x11..=0x1F => ("REG_BOARD_NAME", "ASCII board identifier"),
        0x24 => ("REG_CALIBRATION_VOLTAGE", "f32/u8 calibration voltage"),
        0x28 => ("REG_CALIBRATION_VALID", "u8 calibration valid flag"),
        0x44..=0x47 => ("REG_SENSORx_BUS_ADDR", "u8 per-slot I2C addr or SPI CS index"),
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
        0xE2 => ("RESERVED", "Reserved (TopologyPreset register removed)"),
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
        0x1D7 => ("REG_CALIB_CMD", "u8 calibration command trigger"),
        0x304..=0x30F => ("REG_HARDWARE_UID", "12-byte silicon UID (RO)"),
        0x310..=0x31F => ("REG_MOTOR_CURRENT_OFFSET_B_BASE", "4x f32 phase B current offsets"),
        0x320..=0x323 => ("REG_VEL_D_GAIN", "f32 velocity loop Kd"),
        0x324..=0x327 => ("REG_CURRENT_P_GAIN", "f32 current loop Kp"),
        0x328..=0x32B => ("REG_CURRENT_I_GAIN", "f32 current loop Ki"),
        0x32C..=0x32F => ("REG_CURRENT_D_GAIN", "f32 current loop Kd"),
        0x330..=0x33F => ("REG_JOINT_TARGET_BASE", "4x f32 joint angle targets"),
        0x120 => ("REG_LED", "u8 status LED control"),
        0x121 => ("REG_STATUS_RETURN_LEVEL", "u8 response return level"),
        0x122 => ("REG_REBOOT_CMD", "u8 reboot command (0xF0=Bootloader)"),
        0x123 => ("REG_SAVE_CONFIG_CMD", "u8 NVM persistence command (0x55=Save)"),
        0x124..=0x127 => ("REG_PROFILE_VELOCITY", "f32 trapezoidal profile velocity (rad/s)"),
        0x128..=0x12B => ("REG_PROFILE_ACCELERATION", "f32 trapezoidal profile acceleration (rad/s^2)"),
        0x12C => ("REG_TORQUE_ENABLE", "u8 bridge enable (0=coast, 1=armed)"),
        0x12D => ("REG_OPERATING_MODE", "u8 OperatingMode (0=torque..7=open_angle)"),
        0x12E => ("REG_MOTOR0_TYPE", "u8 runtime motor type slot 0 (0=None,1=BLDC,2=DC,3=Stepper)"),
        0x12F => ("REG_MOTOR1_TYPE", "u8 runtime motor type slot 1 (0=None,1=BLDC,2=DC,3=Stepper)"),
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
        0x1D5 => ("REG_MOTOR2_TYPE", "u8 runtime motor type slot 2 (0=None,1=BLDC,2=DC,3=Stepper)"),
        0x1D6 => ("REG_MOTOR3_TYPE", "u8 runtime motor type slot 3 (0=None,1=BLDC,2=DC,3=Stepper)"),
        0x1D8..=0x1DB => ("REG_HARDWARE_ERROR_STATUS_EXT", "u32 extended fault flags"),
        0x1DC..=0x1DF => ("REG_TOTAL_OPERATING_HOURS", "f32 lifetime operating hours"),
        0x1E0..=0x1E7 => ("REG_TOTAL_REVOLUTIONS", "f64 lifetime shaft revolutions"),
        0x1E8..=0x1F7 => ("REG_FAULT_HISTORY", "16B fault history FIFO"),
        0x1F8..=0x1FB => ("REG_HARDWARE_CAPABILITIES", "u32 equipped peripheral capability mask"),
        REG_SENSOR0_SUPPORTED_MASK..=0x231 => ("REG_SENSOR0_SUPPORTED_MASK", "u16 slot 0 capability bitmask + lock bit"),
        REG_SENSOR1_SUPPORTED_MASK..=0x235 => ("REG_SENSOR1_SUPPORTED_MASK", "u16 slot 1 capability bitmask + lock bit"),
        REG_SENSOR2_SUPPORTED_MASK..=0x239 => ("REG_SENSOR2_SUPPORTED_MASK", "u16 slot 2 capability bitmask + lock bit"),
        REG_SENSOR3_SUPPORTED_MASK..=0x23D => ("REG_SENSOR3_SUPPORTED_MASK", "u16 slot 3 capability bitmask + lock bit"),
        REG_SENSOR_MAP..=0x24B => ("REG_SENSOR_MAP", "4B runtime sensor-to-motor slot map"),
        REG_DRIVER0_CAPABLE_MOTOR_MASK..=0x251 => ("REG_DRIVER0_CAPABLE_MOTOR_MASK", "u16 capable motor types + lock bit, driver slot 0"),
        REG_DRIVER1_CAPABLE_MOTOR_MASK..=0x255 => ("REG_DRIVER1_CAPABLE_MOTOR_MASK", "u16 capable motor types + lock bit, driver slot 1"),
        REG_DRIVER2_CAPABLE_MOTOR_MASK..=0x259 => ("REG_DRIVER2_CAPABLE_MOTOR_MASK", "u16 capable motor types + lock bit, driver slot 2"),
        REG_DRIVER3_CAPABLE_MOTOR_MASK..=0x25D => ("REG_DRIVER3_CAPABLE_MOTOR_MASK", "u16 capable motor types + lock bit, driver slot 3"),
        REG_DRIVER0_HALF_BRIDGE_COUNT => ("REG_DRIVER0_HALF_BRIDGE_COUNT", "u8 half-bridge count, driver slot 0 (0=indexed STEP/DIR)"),
        REG_DRIVER1_HALF_BRIDGE_COUNT => ("REG_DRIVER1_HALF_BRIDGE_COUNT", "u8 half-bridge count, driver slot 1 (0=indexed STEP/DIR)"),
        REG_DRIVER2_HALF_BRIDGE_COUNT => ("REG_DRIVER2_HALF_BRIDGE_COUNT", "u8 half-bridge count, driver slot 2 (0=indexed STEP/DIR)"),
        REG_DRIVER3_HALF_BRIDGE_COUNT => ("REG_DRIVER3_HALF_BRIDGE_COUNT", "u8 half-bridge count, driver slot 3 (0=indexed STEP/DIR)"),
        0x264 => ("REG_OUTER_CONTROLLER0_MODE", "u8 joint 0 outer controller (0=PID,1=ADRC)"),
        0x265 => ("REG_OUTER_CONTROLLER1_MODE", "u8 joint 1 outer controller (0=PID,1=ADRC)"),
        0x266 => ("REG_OUTER_CONTROLLER2_MODE", "u8 joint 2 outer controller (0=PID,1=ADRC)"),
        0x267 => ("REG_OUTER_CONTROLLER3_MODE", "u8 joint 3 outer controller (0=PID,1=ADRC)"),
        0x268..=0x26B => ("REG_JOINT0_ADRC_OMEGA_C", "f32 ADRC omega_c joint 0 (rad/s)"),
        0x26C..=0x26F => ("REG_JOINT0_ADRC_OMEGA_O", "f32 ADRC omega_o joint 0 (rad/s)"),
        0x270..=0x273 => ("REG_JOINT0_ADRC_B0", "f32 ADRC b0 joint 0"),
        0x274..=0x277 => ("REG_JOINT0_ADRC_LIMIT", "f32 ADRC output limit joint 0 (0=unlimited)"),
        0x278..=0x27B => ("REG_JOINT1_ADRC_OMEGA_C", "f32 ADRC omega_c joint 1 (rad/s)"),
        0x27C..=0x27F => ("REG_JOINT1_ADRC_OMEGA_O", "f32 ADRC omega_o joint 1 (rad/s)"),
        0x280..=0x283 => ("REG_JOINT1_ADRC_B0", "f32 ADRC b0 joint 1"),
        0x284..=0x287 => ("REG_JOINT1_ADRC_LIMIT", "f32 ADRC output limit joint 1 (0=unlimited)"),
        0x288..=0x28B => ("REG_JOINT2_ADRC_OMEGA_C", "f32 ADRC omega_c joint 2 (rad/s)"),
        0x28C..=0x28F => ("REG_JOINT2_ADRC_OMEGA_O", "f32 ADRC omega_o joint 2 (rad/s)"),
        0x290..=0x293 => ("REG_JOINT2_ADRC_B0", "f32 ADRC b0 joint 2"),
        0x294..=0x297 => ("REG_JOINT2_ADRC_LIMIT", "f32 ADRC output limit joint 2 (0=unlimited)"),
        0x298..=0x29B => ("REG_JOINT3_ADRC_OMEGA_C", "f32 ADRC omega_c joint 3 (rad/s)"),
        0x29C..=0x29F => ("REG_JOINT3_ADRC_OMEGA_O", "f32 ADRC omega_o joint 3 (rad/s)"),
        0x2A0..=0x2A3 => ("REG_JOINT3_ADRC_B0", "f32 ADRC b0 joint 3"),
        0x2A4..=0x2A7 => ("REG_JOINT3_ADRC_LIMIT", "f32 ADRC output limit joint 3 (0=unlimited)"),
        _ => ("RESERVED", "Unmapped / reserved byte"),
    }
}

/// Returns true if `addr` is the start byte of a canonical named register.
pub fn is_known_register(addr: u16) -> bool {
    matches!(
        addr,
        0x00 | 0x02 | 0x03 | 0x04 | 0x10 | 0x54 | 0x58 | 0x59 | 0x5A | 0x5C | 0x60 | 0x62
            | 0x66 | 0x6A | 0x6E | 0x72 | 0x73 | 0x74 | 0xE8 | 0xEC | 0xF0 | 0xF4 | 0xF8
            | 0xFC | 0x100 | 0x10C | 0x110 | 0x114 | 0x118 | 0x11C | 0x120 | 0x122 | 0x123
            | 0x124 | 0x128 | 0x12C | 0x12D | 0x130 | 0x134 | 0x138 | 0x13C | 0x140 | 0x142
            | 0x144 | 0x148 | 0x14C | 0x150 | 0x154 | 0x16A | 0x16E | 0x172 | 0x176 | 0x180
            | 0x184 | 0x188 | 0x18C | 0x190 | 0x194 | 0x198 | 0x19C | 0x1B0 | 0x1B4 | 0x1B8
            | 0x1BC | 0x1BE | 0x1C0 | 0x1D0 | 0x1D4 | 0x1D5 | 0x1D6 | 0x1F8 | 0x230 | 0x234
            | 0x238 | 0x23C | 0x248 | 0x250 | 0x254 | 0x258 | 0x25C | 0x260 | 0x261 | 0x262
            | 0x263 | 0x12E | 0x12F | 0x264 | 0x265 | 0x266 | 0x267 | 0x268 | 0x26C | 0x270
            | 0x274 | 0x278 | 0x27C | 0x280 | 0x284 | 0x288 | 0x28C | 0x290 | 0x294 | 0x298
            | 0x29C | 0x2A0 | 0x2A4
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
        assert_eq!(REG_SENSOR0_SUPPORTED_MASK, 0x230);
        assert_eq!(REG_SENSOR1_SUPPORTED_MASK, 0x234);
        assert_eq!(REG_SENSOR2_SUPPORTED_MASK, 0x238);
        assert_eq!(REG_SENSOR3_SUPPORTED_MASK, 0x23C);
        assert_eq!(REG_SENSOR_MAP, 0x248);
        assert_eq!(REG_MOTOR0_TYPE, 0x12E);
        assert_eq!(REG_MOTOR1_TYPE, 0x12F);
        assert_eq!(REG_MOTOR2_TYPE, 0x1D5);
        assert_eq!(REG_MOTOR3_TYPE, 0x1D6);
        assert_eq!(REG_DRIVER0_CAPABLE_MOTOR_MASK, 0x250);
        assert_eq!(REG_DRIVER3_CAPABLE_MOTOR_MASK, 0x25C);
        assert_eq!(REG_DRIVER0_HALF_BRIDGE_COUNT, 0x260);
        assert_eq!(reg_motor_type(2), Some(REG_MOTOR2_TYPE as usize));
        assert_eq!(reg_motor_type(4), None);
        // ADRC extended block (0x264..0x2A8), after driver half-bridges.
        assert_eq!(REG_OUTER_CONTROLLER0_MODE, 0x264);
        assert_eq!(reg_outer_controller_mode(3), Some(0x267));
        assert_eq!(reg_adrc_omega_c(0), Some(0x268));
        assert_eq!(reg_adrc_limit(3), Some(0x2A4));
        assert_eq!(reg_adrc_b0(4), None);
        assert!(is_known_register(0x268));
        assert!(is_known_register(0x2A4));
    }

    #[test]
    fn multibus_register_descriptions_match_offsets() {
        assert_eq!(describe_multibus_register(0x000C).0, "MB_ENABLE");
        assert_eq!(describe_multibus_register(0x001C).0, "MB_ANGLE");
        assert_eq!(describe_multibus_register(0x0118).0, "MB_BUS_VOLTAGE");
        assert_eq!(describe_multibus_register(0x0328).0, "MB_BOARD_NAME");
        assert_eq!(describe_multibus_register(0x0374).0, "MB_COUPLING_MASK");
        assert_eq!(describe_multibus_register(0x037C).0, "MB_SCHEMA_HASH");
        assert_eq!(describe_multibus_register(0x0380).0, "MB_MAG_SLOT0");
        assert_eq!(describe_multibus_register(0x03B0).0, "MB_MAG_SLOT3");
        assert_eq!(MB_SENSOR_LUT_CTRL, 0x03C0);
        assert_eq!(MB_SENSOR_LUT_FLAGS, 0x03C1);
        assert_eq!(MB_SENSOR_LUT_LEN, 0x03C2);
        assert_eq!(MB_SENSOR_LUT_INDEX, 0x03C3);
        assert_eq!(MB_SENSOR_LUT_RAW, 0x03C4);
        assert_eq!(MB_SENSOR_LUT_MECH, 0x03C8);
        assert_eq!(MB_RAW_ANGLE, 0x03CC);
        assert_eq!(describe_multibus_register(0x03C0).0, "MB_SENSOR_LUT_CTRL");
        assert_eq!(describe_multibus_register(0x03C1).0, "MB_SENSOR_LUT_FLAGS");
        assert_eq!(describe_multibus_register(0x03C2).0, "MB_SENSOR_LUT_LEN");
        assert_eq!(describe_multibus_register(0x03C3).0, "MB_SENSOR_LUT_INDEX");
        assert_eq!(describe_multibus_register(0x03C4).0, "MB_SENSOR_LUT_RAW");
        assert_eq!(describe_multibus_register(0x03C8).0, "MB_SENSOR_LUT_MECH");
        assert_eq!(describe_multibus_register(0x03CC).0, "MB_RAW_ANGLE");
        assert_eq!(MB_REBOOT_APP, 0x03D0);
        assert_eq!(describe_multibus_register(0x03D0).0, "MB_REBOOT_APP");
        assert_eq!(MB_I2C_PROXY_CMD, 0x03D4);
        assert_eq!(MB_I2C_PROXY_STATUS, 0x03D5);
        assert_eq!(MB_I2C_PROXY_ADDR, 0x03D6);
        assert_eq!(MB_I2C_PROXY_LEN, 0x03D7);
        assert_eq!(MB_I2C_PROXY_REG, 0x03D8);
        assert_eq!(MB_I2C_PROXY_DATA, 0x03DC);
        assert_eq!(describe_multibus_register(0x03D4).0, "MB_I2C_PROXY_CMD");
        assert_eq!(describe_multibus_register(0x03D5).0, "MB_I2C_PROXY_STATUS");
        assert_eq!(describe_multibus_register(0x03D6).0, "MB_I2C_PROXY_ADDR");
        assert_eq!(describe_multibus_register(0x03D7).0, "MB_I2C_PROXY_LEN");
        assert_eq!(describe_multibus_register(0x03D8).0, "MB_I2C_PROXY_REG");
        assert_eq!(describe_multibus_register(0x03DC).0, "MB_I2C_PROXY_DATA");
        assert_eq!(describe_multibus_register(0x03E3).0, "MB_I2C_PROXY_DATA");
        assert_eq!(MB_SET_ZERO_CMD, 0x03E4);
        assert_eq!(CMD_SET_ZERO_NONE, 0);
        assert_eq!(CMD_SET_ZERO_MANUAL, 1);
        assert_eq!(CMD_SET_ZERO_MIDPOINT, 2);
        assert_eq!(describe_multibus_register(0x03E4).0, "MB_SET_ZERO_CMD");
    }

    #[test]
    fn motor_type_options_filter_by_mask_and_lock() {
        let bldc_dc = MotorType::Bldc.bit() | MotorType::Dc.bit();
        assert_eq!(
            motor_type_options(bldc_dc, true),
            vec![MotorType::None, MotorType::Bldc, MotorType::Dc]
        );
        // Locked tmc2209: Stepper only, no None/dropdown freedom.
        assert_eq!(
            motor_type_options(MotorType::Stepper.bit(), false),
            vec![MotorType::Stepper]
        );
        assert_eq!(
            motor_type_label(MotorType::Stepper, false, false),
            "Stepper (Locked)"
        );
        assert_eq!(
            motor_type_label(MotorType::Bldc, true, false),
            "BLDC (Voltage / Total-Current Mode)"
        );
        assert_eq!(motor_type_label(MotorType::Bldc, true, true), "BLDC");

        let raw = encode_driver_capable_motor_mask(MotorType::Stepper.bit(), false);
        assert_eq!(raw & MOTOR_MASK_LOCKED_BIT, MOTOR_MASK_LOCKED_BIT);
        assert_eq!(
            decode_driver_capable_motor_mask(raw),
            (MotorType::Stepper.bit(), false)
        );
    }

    #[test]
    fn half_bridge_budget_label_counts_claims() {
        let label = half_bridge_budget_label(
            &[
                MotorType::Stepper,
                MotorType::Dc,
                MotorType::Dc,
                MotorType::Stepper,
            ],
            &[4, 3, 3, 0],
        );
        assert_eq!(
            label,
            "[Stepper (4)][DC (2)][DC (2)]  8 / 10 Half-Bridges Used"
        );
    }

    #[test]
    fn decode_ascii_board_name_filters_erased_flash() {
        let mut waist = [0u8; 16];
        waist[..5].copy_from_slice(b"Waist");
        assert_eq!(decode_ascii_board_name(&waist), Some("Waist".to_string()));
        assert_eq!(decode_ascii_board_name(&[0u8; 16]), Some(String::new()));
        assert_eq!(decode_ascii_board_name(&[0xFF, 0xFF, 0xFF, 0x00]), None);
        assert_eq!(decode_ascii_board_name(b"Torso\0garbage\xff"), Some("Torso".to_string()));
        assert_eq!(decode_ascii_board_name(&[]), None);
    }
}
