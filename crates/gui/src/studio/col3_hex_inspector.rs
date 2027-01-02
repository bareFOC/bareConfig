//! 384-Byte / 512-Byte Control Table Hex Inspector with live register decoding & typed editing.

use egui::{CornerRadius, Frame, Margin, RichText, Stroke, Ui};
use bareconfig_core::engine::registers::{
    describe_register, is_known_register, CONTROL_TABLE_SIZE,
};
use bareconfig_core::engine::worker::{WorkerCommand, WorkerHandles};
use crate::theme::ThemeMode;
use crate::ui_kit;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RegisterEditFormat {
    #[default]
    U8,
    U16,
    F32,
    HexBytes,
}

impl RegisterEditFormat {
    fn label(self) -> &'static str {
        match self {
            Self::U8 => "u8",
            Self::U16 => "u16",
            Self::F32 => "f32",
            Self::HexBytes => "Hex",
        }
    }

    fn byte_len(self) -> usize {
        match self {
            Self::U8 => 1,
            Self::U16 => 2,
            Self::F32 => 4,
            Self::HexBytes => 4,
        }
    }
}

pub struct HexInspectorState {
    pub table_bytes: Vec<u8>,
    pub selected_address: Option<u16>,
    pub search_query: String,
    pub edit_format: RegisterEditFormat,
    pub edit_input: String,
    pub edit_status: String,
    pub edit_status_is_err: bool,
    /// When `true` (default), automatically refreshes the register table at 2 Hz.
    pub auto_refresh: bool,
    /// Timestamp (`ui.input(|i| i.time)`) of the last auto-refresh request.
    pub last_refresh_s: f64,
}

impl Default for HexInspectorState {
    fn default() -> Self {
        // Start zeroed so stale/fabricated defaults never masquerade as live
        // hardware register values before `ReadControlTable` completes.
        let table = vec![0u8; CONTROL_TABLE_SIZE];

        Self {
            table_bytes: table,
            selected_address: None,
            search_query: String::new(),
            edit_format: RegisterEditFormat::U8,
            edit_input: String::new(),
            edit_status: String::new(),
            edit_status_is_err: false,
            auto_refresh: true,
            last_refresh_s: -1.0,
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct HumanRegEntry {
    addr: u16,
    name: &'static str,
    ty: &'static str,
    byte_len: usize,
    command: &'static str,
}

/// Human-readable MultiBus register catalog with value types and command hints.
const MULTIBUS_REGS: &[HumanRegEntry] = &[
    HumanRegEntry { addr: 0x0000, name: "MB_STATUS", ty: "u32", byte_len: 4, command: "RO status flags" },
    HumanRegEntry { addr: 0x0004, name: "MB_TARGET", ty: "f32", byte_len: 4, command: "Setpoint (rad / rad/s / A / V)" },
    HumanRegEntry { addr: 0x0008, name: "MB_ENABLE_ALL", ty: "u8", byte_len: 1, command: "0=Disable all, 1=Enable all" },
    HumanRegEntry { addr: 0x000C, name: "MB_ENABLE", ty: "u8", byte_len: 1, command: "0=Disable, 1=Enable motor" },
    HumanRegEntry { addr: 0x0010, name: "MB_CONTROL_MODE", ty: "u8", byte_len: 1, command: "0=Torque, 1=Vel, 2=Angle, 3=OL" },
    HumanRegEntry { addr: 0x0014, name: "MB_TORQUE_MODE", ty: "u8", byte_len: 1, command: "0=Voltage, 1=DC, 2=FOC" },
    HumanRegEntry { addr: 0x001C, name: "MB_ANGLE", ty: "f32", byte_len: 4, command: "RO rotor angle (rad)" },
    HumanRegEntry { addr: 0x0028, name: "MB_VELOCITY", ty: "f32", byte_len: 4, command: "RO velocity (rad/s)" },
    HumanRegEntry { addr: 0x002C, name: "MB_SENSOR_ANGLE", ty: "f32", byte_len: 4, command: "RO raw sensor angle (rad)" },
    HumanRegEntry { addr: 0x0068, name: "MB_CURRENT_Q", ty: "f32", byte_len: 4, command: "RO q-axis current (A)" },
    HumanRegEntry { addr: 0x006C, name: "MB_CURRENT_D", ty: "f32", byte_len: 4, command: "RO d-axis current (A)" },
    HumanRegEntry { addr: 0x008C, name: "MB_VEL_PID_P", ty: "f32", byte_len: 4, command: "Velocity PID Kp" },
    HumanRegEntry { addr: 0x0090, name: "MB_VEL_PID_I", ty: "f32", byte_len: 4, command: "Velocity PID Ki" },
    HumanRegEntry { addr: 0x0094, name: "MB_VEL_PID_D", ty: "f32", byte_len: 4, command: "Velocity PID Kd" },
    HumanRegEntry { addr: 0x00A4, name: "MB_ANG_PID_P", ty: "f32", byte_len: 4, command: "Angle PID Kp" },
    HumanRegEntry { addr: 0x00A8, name: "MB_ANG_PID_I", ty: "f32", byte_len: 4, command: "Angle PID Ki" },
    HumanRegEntry { addr: 0x00AC, name: "MB_ANG_PID_D", ty: "f32", byte_len: 4, command: "Angle PID Kd" },
    HumanRegEntry { addr: 0x00BC, name: "MB_CUR_Q_PID_P", ty: "f32", byte_len: 4, command: "Current Iq PID Kp" },
    HumanRegEntry { addr: 0x00C0, name: "MB_CUR_Q_PID_I", ty: "f32", byte_len: 4, command: "Current Iq PID Ki" },
    HumanRegEntry { addr: 0x00EC, name: "MB_VOLTAGE_LIMIT", ty: "f32", byte_len: 4, command: "Voltage limit (V)" },
    HumanRegEntry { addr: 0x00F0, name: "MB_CURRENT_LIMIT", ty: "f32", byte_len: 4, command: "Current limit (A)" },
    HumanRegEntry { addr: 0x00F4, name: "MB_VELOCITY_LIMIT", ty: "f32", byte_len: 4, command: "Velocity limit (rad/s)" },
    HumanRegEntry { addr: 0x0108, name: "MB_MIN_POS_LIMIT", ty: "f32", byte_len: 4, command: "Min angle limit (rad)" },
    HumanRegEntry { addr: 0x010C, name: "MB_MAX_POS_LIMIT", ty: "f32", byte_len: 4, command: "Max angle limit (rad)" },
    HumanRegEntry { addr: 0x0114, name: "MB_HW_ERROR", ty: "u16", byte_len: 2, command: "RO hardware error flags" },
    HumanRegEntry { addr: 0x0118, name: "MB_BUS_VOLTAGE", ty: "f32", byte_len: 4, command: "RO supply voltage (V)" },
    HumanRegEntry { addr: 0x011C, name: "MB_TEMPERATURE", ty: "f32", byte_len: 4, command: "RO MCU temp (°C)" },
    HumanRegEntry { addr: 0x0124, name: "MB_ZERO_ELEC_ANG", ty: "f32", byte_len: 4, command: "Zero electric angle (rad)" },
    HumanRegEntry { addr: 0x0128, name: "MB_SENSOR_DIR", ty: "i8", byte_len: 1, command: "Sensor direction (1=CW, -1/0xFF=CCW)" },
    HumanRegEntry { addr: 0x0130, name: "MB_POLE_PAIRS", ty: "u8", byte_len: 1, command: "Motor pole pairs" },
    HumanRegEntry { addr: 0x0158, name: "MB_MOTOR_SELECT", ty: "u8", byte_len: 1, command: "Active motor slot (0..3)" },
    HumanRegEntry { addr: 0x015C, name: "MB_NUM_MOTORS", ty: "u8", byte_len: 1, command: "RO motor slot count" },
    HumanRegEntry { addr: 0x0164, name: "MB_MOTOR_ADDR", ty: "u8", byte_len: 1, command: "Node 7-bit I2C address" },
    HumanRegEntry { addr: 0x016C, name: "MB_GEAR_RATIO", ty: "f32", byte_len: 4, command: "Output/motor gear ratio" },
    HumanRegEntry { addr: 0x0208, name: "MB_CALIB_CMD", ty: "u8", byte_len: 1, command: "Write 1 to run alignment" },
    HumanRegEntry { addr: 0x021C, name: "MB_SENSOR_FREQ", ty: "u32", byte_len: 4, command: "Sensor I2C clock (Hz)" },
    HumanRegEntry { addr: 0x0220, name: "MB_SENSOR_RANGE", ty: "u8", byte_len: 1, command: "TMAG range (0=Low, 1=High)" },
    HumanRegEntry { addr: 0x0224, name: "MB_SENSOR_AVG", ty: "u8", byte_len: 1, command: "Averaging (0..5)" },
    HumanRegEntry { addr: 0x0228, name: "MB_SENSOR_CRC", ty: "u8", byte_len: 1, command: "0=Off, 1=CRC enabled" },
    HumanRegEntry { addr: 0x0248, name: "MB_SENSOR0_TYPE", ty: "u8", byte_len: 1, command: "Slot 0 type (2=TMAG5273)" },
    HumanRegEntry { addr: 0x024C, name: "MB_SENSOR1_TYPE", ty: "u8", byte_len: 1, command: "Slot 1 type (2=TMAG5273)" },
    HumanRegEntry { addr: 0x0250, name: "MB_SENSOR2_TYPE", ty: "u8", byte_len: 1, command: "Slot 2 type (2=TMAG5273)" },
    HumanRegEntry { addr: 0x0254, name: "MB_SENSOR3_TYPE", ty: "u8", byte_len: 1, command: "Slot 3 type (2=TMAG5273)" },
    HumanRegEntry { addr: 0x0258, name: "MB_SENSOR0_ADDR", ty: "u8", byte_len: 1, command: "Slot 0 7-bit I2C addr" },
    HumanRegEntry { addr: 0x025C, name: "MB_SENSOR1_ADDR", ty: "u8", byte_len: 1, command: "Slot 1 7-bit I2C addr" },
    HumanRegEntry { addr: 0x0260, name: "MB_SENSOR2_ADDR", ty: "u8", byte_len: 1, command: "Slot 2 7-bit I2C addr" },
    HumanRegEntry { addr: 0x0264, name: "MB_SENSOR3_ADDR", ty: "u8", byte_len: 1, command: "Slot 3 7-bit I2C addr" },
    HumanRegEntry { addr: 0x0268, name: "MB_CMD_SCAN", ty: "u8", byte_len: 1, command: "Write 1 to scan I2C sensors" },
    HumanRegEntry { addr: 0x026C, name: "MB_SCAN_COUNT", ty: "u8", byte_len: 1, command: "RO detected sensor count" },
    HumanRegEntry { addr: 0x0270, name: "MB_SCAN_S0", ty: "hex", byte_len: 4, command: "RO [type, addr, kHz_lo, hi]" },
    HumanRegEntry { addr: 0x0274, name: "MB_SCAN_S1", ty: "hex", byte_len: 4, command: "RO [type, addr, kHz_lo, hi]" },
    HumanRegEntry { addr: 0x0278, name: "MB_SCAN_S2", ty: "hex", byte_len: 4, command: "RO [type, addr, kHz_lo, hi]" },
    HumanRegEntry { addr: 0x027C, name: "MB_SCAN_S3", ty: "hex", byte_len: 4, command: "RO [type, addr, kHz_lo, hi]" },
    HumanRegEntry { addr: 0x0328, name: "MB_BOARD_NAME", ty: "ascii", byte_len: 16, command: "Persistent board name (16B)" },
    HumanRegEntry { addr: 0x036C, name: "MB_SENSOR_MAG_RANGES", ty: "hex", byte_len: 4, command: "Per-slot TMAG range [b0=Z, b1=XY; 0=Low, 1=High]" },
    HumanRegEntry { addr: 0x0370, name: "MB_SAVE_CONFIG", ty: "u8", byte_len: 1, command: "Write 0x55 to save Flash" },
    HumanRegEntry { addr: 0x0374, name: "MB_COUPLING_MASK", ty: "u8", byte_len: 1, command: "2-DOF coupling bitmask" },
    HumanRegEntry { addr: 0x0378, name: "MB_SENSOR_MAP", ty: "hex", byte_len: 4, command: "Motor→sensor slot map [4B]" },
    HumanRegEntry { addr: 0x0380, name: "MB_MAG_SLOT0", ty: "f32[4]", byte_len: 16, command: "RO S0 [Bx, By, Bz, |B|] mT" },
    HumanRegEntry { addr: 0x0390, name: "MB_MAG_SLOT1", ty: "f32[4]", byte_len: 16, command: "RO S1 [Bx, By, Bz, |B|] mT" },
    HumanRegEntry { addr: 0x03A0, name: "MB_MAG_SLOT2", ty: "f32[4]", byte_len: 16, command: "RO S2 [Bx, By, Bz, |B|] mT" },
    HumanRegEntry { addr: 0x03B0, name: "MB_MAG_SLOT3", ty: "f32[4]", byte_len: 16, command: "RO S3 [Bx, By, Bz, |B|] mT" },
    HumanRegEntry { addr: 0x03F0, name: "MB_DISABLE_MODES", ty: "hex", byte_len: 4, command: "Per-motor disable mode [0=Coast, 1=Brake]" },
];

fn decode_human_value(table: &[u8], entry: &HumanRegEntry) -> String {
    let idx = entry.addr as usize;
    let end = (idx + entry.byte_len).min(table.len());
    if idx >= table.len() {
        return "—".to_string();
    }
    let slice = &table[idx..end];
    match entry.ty {
        "u8" => {
            let v = slice[0];
            format!("{v} (0x{v:02X})")
        }
        "u16" if slice.len() >= 2 => {
            let v = u16::from_le_bytes([slice[0], slice[1]]);
            format!("{v} (0x{v:04X})")
        }
        "u32" if slice.len() >= 4 => {
            let v = u32::from_le_bytes([slice[0], slice[1], slice[2], slice[3]]);
            format!("{v} (0x{v:08X})")
        }
        "f32" if slice.len() >= 4 => {
            let v = f32::from_le_bytes([slice[0], slice[1], slice[2], slice[3]]);
            if v.is_finite() { format!("{v:.3}") } else { "NaN".to_string() }
        }
        "f32[4]" if slice.len() >= 16 => {
            let bx = f32::from_le_bytes([slice[0], slice[1], slice[2], slice[3]]);
            let by = f32::from_le_bytes([slice[4], slice[5], slice[6], slice[7]]);
            let bz = f32::from_le_bytes([slice[8], slice[9], slice[10], slice[11]]);
            let bn = f32::from_le_bytes([slice[12], slice[13], slice[14], slice[15]]);
            if [bx, by, bz, bn].iter().all(|v| v.is_finite() && v.abs() <= 500.0) {
                format!("X {bx:+.1} Y {by:+.1} Z {bz:+.1} |B| {bn:.1}")
            } else {
                "—".to_string()
            }
        }
        "ascii" => {
            let s = slice.split(|&b| b == 0).next().unwrap_or(&[]);
            let txt = String::from_utf8_lossy(s);
            if txt.trim().is_empty() { "(empty)".to_string() } else { format!("\"{}\"", txt.trim()) }
        }
        _ => slice.iter().map(|b| format!("{b:02X}")).collect::<Vec<_>>().join(" "),
    }
}

/// Returns true for read-only silicon identity, telemetry, fault, and capability spans.
pub fn is_readonly_address(addr: u16) -> bool {
    matches!(
        addr,
        0x0000..=0x000A
            | 0x0140..=0x016F
            | 0x0180..=0x0197
            | 0x019C..=0x01A7
            | 0x01D0..=0x01D4
            | 0x01D8..=0x01FB
            | 0x0230..=0x023F
            | 0x0250..=0x0263
    )
}

fn infer_default_format(addr: u16) -> RegisterEditFormat {
    let (_, desc) = describe_register(addr);
    let lower = desc.to_ascii_lowercase();
    if lower.starts_with("f32") {
        RegisterEditFormat::F32
    } else if lower.starts_with("u16") || lower.starts_with("i16") {
        RegisterEditFormat::U16
    } else if lower.starts_with("u32") {
        RegisterEditFormat::HexBytes
    } else {
        RegisterEditFormat::U8
    }
}

fn format_current_value(table: &[u8], addr: u16, fmt: RegisterEditFormat) -> String {
    let idx = addr as usize;
    match fmt {
        RegisterEditFormat::U8 => format!("{}", table.get(idx).copied().unwrap_or(0)),
        RegisterEditFormat::U16 => {
            if idx + 2 <= table.len() {
                let v = u16::from_le_bytes([table[idx], table[idx + 1]]);
                format!("{v}")
            } else {
                "0".to_string()
            }
        }
        RegisterEditFormat::F32 => {
            if idx + 4 <= table.len() {
                let v = f32::from_le_bytes([table[idx], table[idx + 1], table[idx + 2], table[idx + 3]]);
                format!("{v:.4}")
            } else {
                "0.0".to_string()
            }
        }
        RegisterEditFormat::HexBytes => {
            let end = (idx + 4).min(table.len());
            table[idx..end]
                .iter()
                .map(|b| format!("{b:02X}"))
                .collect::<Vec<_>>()
                .join(" ")
        }
    }
}

fn parse_register_edit(input: &str, fmt: RegisterEditFormat) -> Result<Vec<u8>, String> {
    let s = input.trim();
    if s.is_empty() {
        return Err("Enter a value before writing.".to_string());
    }
    match fmt {
        RegisterEditFormat::U8 => {
            let val = if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
                u8::from_str_radix(hex, 16).map_err(|_| format!("Invalid hex u8 '{s}'"))?
            } else {
                s.parse::<u8>().map_err(|_| format!("Invalid u8 '{s}' (0..=255)"))?
            };
            Ok(vec![val])
        }
        RegisterEditFormat::U16 => {
            let val = if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
                u16::from_str_radix(hex, 16).map_err(|_| format!("Invalid hex u16 '{s}'"))?
            } else {
                s.parse::<u16>().map_err(|_| format!("Invalid u16 '{s}' (0..=65535)"))?
            };
            Ok(val.to_le_bytes().to_vec())
        }
        RegisterEditFormat::F32 => {
            let val = s.parse::<f32>().map_err(|_| format!("Invalid f32 '{s}'"))?;
            if !val.is_finite() {
                return Err("Float value must be finite.".to_string());
            }
            Ok(val.to_le_bytes().to_vec())
        }
        RegisterEditFormat::HexBytes => {
            let cleaned = s.replace(',', " ").replace("0x", " ").replace("0X", " ");
            let tokens: Vec<&str> = cleaned.split_whitespace().collect();
            if tokens.is_empty() {
                return Err("Enter hex bytes (e.g. 01 00).".to_string());
            }
            let mut bytes = Vec::with_capacity(tokens.len());
            for tok in tokens {
                let b = u8::from_str_radix(tok, 16)
                    .map_err(|_| format!("Invalid hex byte '{tok}'"))?;
                bytes.push(b);
            }
            Ok(bytes)
        }
    }
}

pub fn render_hex_inspector(
    state: &mut HexInspectorState,
    ui: &mut Ui,
    worker: &WorkerHandles,
    theme: &ThemeMode,
    node_id: u8,
) {
    let content_w = ui.available_width().max(320.0);
    let status_text = state.edit_status.clone();
    let status_banner = if status_text.is_empty() {
        None
    } else {
        Some((
            status_text.as_str(),
            if state.edit_status_is_err {
                theme.error()
            } else {
                theme.success()
            },
        ))
    };

    let mut do_read_table = false;
    let mut do_clear_sel = false;

    // 2 Hz auto-refresh when enabled (default ON); manual Refresh always works.
    let now_s = ui.input(|i| i.time);
    if state.auto_refresh && (state.last_refresh_s < 0.0 || (now_s - state.last_refresh_s) >= 0.50) {
        state.last_refresh_s = now_s;
        do_read_table = true;
    }

    ui_kit::workspace_header(
        ui,
        theme,
        content_w,
        "clipboard-list",
        &format!("Control Table · 0x{node_id:02X}"),
        "Inspect and write live registers with human-readable types, commands, and 2 Hz auto-refresh.",
        status_banner,
        |ui| {
            let auto_lbl = if state.auto_refresh {
                "Auto: 2 Hz"
            } else {
                "Paused (Manual)"
            };
            if ui_kit::compact_button(ui, theme, auto_lbl, state.auto_refresh).clicked() {
                state.auto_refresh = !state.auto_refresh;
                if state.auto_refresh {
                    state.last_refresh_s = -1.0;
                }
            }
            if ui_kit::primary_button(ui, theme, "Refresh", true).clicked() {
                do_read_table = true;
                state.last_refresh_s = now_s;
            }
            if state.selected_address.is_some()
                && ui_kit::secondary_button(ui, theme, "Clear Selection", true).clicked()
            {
                do_clear_sel = true;
            }
        },
    );

    if do_read_table {
        worker.send(WorkerCommand::ReadControlTable { node_id });
        if !state.auto_refresh {
            state.edit_status = format!("Refreshed control table from 0x{node_id:02X}");
            state.edit_status_is_err = false;
        }
    }
    if state.auto_refresh {
        ui.ctx().request_repaint_after(std::time::Duration::from_millis(500));
    }
    if do_clear_sel {
        state.selected_address = None;
        state.edit_status.clear();
    }

    ui.add_space(ui_kit::COL_GAP);

    // Human-readable register inspector table (filterable, click row to edit below)
    ui_kit::section_card(ui, theme, content_w, |ui, _inner_w| {
        ui.horizontal_wrapped(|ui| {
            ui.label(
                RichText::new("READABLE REGISTERS & COMMANDS")
                    .size(10.5)
                    .strong()
                    .color(theme.text_muted()),
            );
            ui.add_space(8.0);
            ui.label(
                RichText::new(if state.auto_refresh {
                    "Live · updating at 2 Hz"
                } else {
                    "Manual mode · click Refresh to update"
                })
                .size(10.5)
                .color(if state.auto_refresh {
                    theme.success()
                } else {
                    theme.warning()
                }),
            );
        });
        ui.add_space(6.0);
        let q = state.search_query.trim().to_ascii_lowercase();
        egui::ScrollArea::horizontal()
            .id_salt("human_reg_table_hscroll")
            .show(ui, |ui| {
                egui::ScrollArea::vertical()
                    .id_salt("human_reg_table_vscroll")
                    .max_height(260.0)
                    .show(ui, |ui| {
                        egui::Grid::new("human_reg_table_grid")
                            .striped(true)
                            .num_columns(5)
                            .spacing(egui::vec2(14.0, 4.0))
                            .show(ui, |ui| {
                                for h in ["Address", "Register / Command", "Type", "Decoded Value", "Raw Hex"] {
                                    ui.label(
                                        RichText::new(h)
                                            .size(11.0)
                                            .strong()
                                            .color(theme.text_muted()),
                                    );
                                }
                                ui.end_row();
                                for entry in MULTIBUS_REGS {
                                    let addr_str = format!("0x{:04X}", entry.addr);
                                    if !q.is_empty()
                                        && !addr_str.to_ascii_lowercase().contains(&q)
                                        && !entry.name.to_ascii_lowercase().contains(&q)
                                        && !entry.command.to_ascii_lowercase().contains(&q)
                                    {
                                        continue;
                                    }
                                    let sel = state.selected_address == Some(entry.addr);
                                    if ui
                                        .selectable_label(
                                            sel,
                                            RichText::new(&addr_str).monospace().size(11.0).color(theme.info()),
                                        )
                                        .clicked()
                                    {
                                        state.selected_address = Some(entry.addr);
                                        state.edit_format = infer_default_format(entry.addr);
                                        state.edit_input = format_current_value(
                                            &state.table_bytes,
                                            entry.addr,
                                            state.edit_format,
                                        );
                                    }
                                    ui.label(
                                        RichText::new(format!("{} — {}", entry.name, entry.command))
                                            .size(11.0)
                                            .color(theme.base_content()),
                                    );
                                    ui.label(
                                        RichText::new(entry.ty)
                                            .monospace()
                                            .size(10.5)
                                            .color(theme.warning()),
                                    );
                                    ui.label(
                                        RichText::new(decode_human_value(&state.table_bytes, entry))
                                            .monospace()
                                            .size(11.0)
                                            .strong()
                                            .color(theme.base_content()),
                                    );
                                    let idx = entry.addr as usize;
                                    let end = (idx + entry.byte_len.min(8)).min(state.table_bytes.len());
                                    let hex = if idx < state.table_bytes.len() {
                                        state.table_bytes[idx..end]
                                            .iter()
                                            .map(|b| format!("{b:02X}"))
                                            .collect::<Vec<_>>()
                                            .join(" ")
                                    } else {
                                        "—".to_string()
                                    };
                                    ui.label(
                                        RichText::new(hex)
                                            .monospace()
                                            .size(10.5)
                                            .color(theme.text_muted()),
                                    );
                                    ui.end_row();
                                }
                            });
                    });
            });
    });

    ui.add_space(ui_kit::COL_GAP);

    ui_kit::section_card(ui, theme, content_w, |ui, _inner_w| {
        ui.horizontal_wrapped(|ui| {
            ui.label(
                RichText::new("Filter:")
                    .size(12.0)
                    .strong()
                    .color(theme.text_muted()),
            );
            ui.add(
                egui::TextEdit::singleline(&mut state.search_query)
                    .hint_text("Address (0x0040) or register name...")
                    .desired_width(240.0),
            );
            if !state.search_query.is_empty()
                && ui_kit::compact_button(ui, theme, "Clear", false).clicked()
            {
                state.search_query.clear();
            }

            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.label(
                    RichText::new("Selected")
                        .size(11.0)
                        .strong()
                        .color(theme.warning()),
                );
                ui.add_space(8.0);
                ui.label(
                    RichText::new("Known register")
                        .size(11.0)
                        .strong()
                        .color(theme.info()),
                );
            });
        });

        // Selected register details + inline typed editor banner
        if let Some(addr) = state.selected_address {
            let (reg_name, reg_desc) = describe_register(addr);
            let idx = addr as usize;
            let val_u8 = state.table_bytes.get(idx).copied().unwrap_or(0);
            let val_u16 = if idx + 2 <= state.table_bytes.len() {
                u16::from_le_bytes([state.table_bytes[idx], state.table_bytes[idx + 1]])
            } else {
                0
            };
            let val_f32 = if idx + 4 <= state.table_bytes.len() {
                let mut buf = [0u8; 4];
                buf.copy_from_slice(&state.table_bytes[idx..idx + 4]);
                f32::from_le_bytes(buf)
            } else {
                0.0
            };
            let readonly = is_readonly_address(addr);

            ui.add_space(8.0);
            Frame::new()
                .fill(theme.base_100())
                .stroke(Stroke::new(1.0, theme.base_300()))
                .corner_radius(CornerRadius::same(ui_kit::BTN_RADIUS))
                .inner_margin(Margin::symmetric(12, 9))
                .show(ui, |ui| {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(
                            RichText::new(format!("0x{addr:04X}"))
                                .monospace()
                                .strong()
                                .color(theme.info()),
                        );
                        ui.label(
                            RichText::new(format!("{reg_name} ({reg_desc})"))
                                .size(12.0)
                                .strong()
                                .color(theme.base_content()),
                        );
                        if readonly {
                            ui.label(
                                RichText::new("READ-ONLY")
                                    .monospace()
                                    .size(10.5)
                                    .strong()
                                    .color(theme.warning()),
                            );
                        }
                        ui.label(
                            RichText::new(format!(
                                "u8: {val_u8} (0x{val_u8:02X}) · u16: {val_u16} · f32: {val_f32:.4}"
                            ))
                            .monospace()
                            .size(11.5)
                            .color(theme.text_muted()),
                        );
                    });

                    ui.add_space(6.0);
                    ui.horizontal_wrapped(|ui| {
                        ui.label(
                            RichText::new("Type:")
                                .size(11.5)
                                .color(theme.text_muted()),
                        );
                        for fmt in [
                            RegisterEditFormat::U8,
                            RegisterEditFormat::U16,
                            RegisterEditFormat::F32,
                            RegisterEditFormat::HexBytes,
                        ] {
                            let active = state.edit_format == fmt;
                            if ui_kit::compact_button(ui, theme, fmt.label(), active).clicked() {
                                state.edit_format = fmt;
                                state.edit_input = format_current_value(&state.table_bytes, addr, fmt);
                            }
                        }

                        ui.add_enabled(
                            !readonly,
                            egui::TextEdit::singleline(&mut state.edit_input)
                                .font(egui::TextStyle::Monospace)
                                .hint_text(match state.edit_format {
                                    RegisterEditFormat::U8 => "e.g. 7 or 0x07",
                                    RegisterEditFormat::U16 => "e.g. 500",
                                    RegisterEditFormat::F32 => "e.g. 12.5",
                                    RegisterEditFormat::HexBytes => "e.g. 00 00 48 41",
                                })
                                .desired_width(150.0),
                        );

                        if ui_kit::primary_button(ui, theme, "Write", !readonly).clicked() {
                            match parse_register_edit(&state.edit_input, state.edit_format) {
                                Ok(bytes) => {
                                    let end = idx + bytes.len();
                                    if end > state.table_bytes.len() {
                                        state.edit_status =
                                            "Write exceeds 512-byte control table boundary.".to_string();
                                        state.edit_status_is_err = true;
                                    } else {
                                        state.table_bytes[idx..end].copy_from_slice(&bytes);
                                        worker.send(WorkerCommand::WriteRegister {
                                            node_id,
                                            address: addr,
                                            data: bytes.clone(),
                                        });
                                        state.edit_status = format!(
                                            "Wrote {} byte(s) to 0x{addr:04X} ({reg_name}) on Node #{node_id}",
                                            bytes.len()
                                        );
                                        state.edit_status_is_err = false;
                                    }
                                }
                                Err(err) => {
                                    state.edit_status = err;
                                    state.edit_status_is_err = true;
                                }
                            }
                        }

                        if ui_kit::secondary_button(ui, theme, "Read", true).clicked() {
                            let len = state.edit_format.byte_len().min(state.table_bytes.len().saturating_sub(idx)).max(1);
                            worker.send(WorkerCommand::ReadRegister {
                                node_id,
                                address: addr,
                                len,
                            });
                            state.edit_status =
                                format!("Requested {len}-byte read at 0x{addr:04X} on Node #{node_id}");
                            state.edit_status_is_err = false;
                        }
                    });
                });
        }

        ui.add_space(8.0);
        ui.separator();
        ui.add_space(8.0);

        let query = state.search_query.trim().to_ascii_lowercase();
        let scroll_h = (ui.available_height() - 8.0).max(200.0);

        // Hex rows table
        egui::ScrollArea::vertical()
            .max_height(scroll_h)
            .show(ui, |ui| {
                let total_rows = state.table_bytes.len().div_ceil(16);
                for row in 0..total_rows {
                    let row_addr = (row * 16) as u16;
                    if !query.is_empty() && !row_matches_query(row_addr, &query) {
                        continue;
                    }

                    ui.horizontal(|ui| {
                        // Address offset
                        ui.label(
                            RichText::new(format!("0x{row_addr:04X}"))
                                .monospace()
                                .color(theme.text_muted()),
                        );

                        // 16 Hex bytes
                        for col in 0..16 {
                            let addr = row_addr + col;
                            if let Some(&byte) = state.table_bytes.get(addr as usize) {
                                let is_selected = state.selected_address == Some(addr);
                                let is_named = is_known_register(addr);

                                let color = if is_selected {
                                    theme.warning()
                                } else if is_named {
                                    theme.info()
                                } else if byte != 0 {
                                    theme.base_content()
                                } else {
                                    theme.text_muted()
                                };

                                let text =
                                    RichText::new(format!("{byte:02X}")).monospace().color(color);
                                if ui
                                    .add(egui::Label::new(text).sense(egui::Sense::click()))
                                    .clicked()
                                {
                                    state.selected_address = Some(addr);
                                    let fmt = infer_default_format(addr);
                                    state.edit_format = fmt;
                                    state.edit_input =
                                        format_current_value(&state.table_bytes, addr, fmt);
                                    state.edit_status.clear();
                                }
                            }
                        }

                        // ASCII preview
                        let mut ascii = String::with_capacity(16);
                        for col in 0..16 {
                            let addr = (row_addr + col) as usize;
                            if let Some(&b) = state.table_bytes.get(addr) {
                                if b.is_ascii_graphic() || b == b' ' {
                                    ascii.push(b as char);
                                } else {
                                    ascii.push('.');
                                }
                            }
                        }
                        ui.label(RichText::new(ascii).monospace().color(theme.text_muted()));
                    });
                }
            });
    });
}

fn row_matches_query(row_addr: u16, query: &str) -> bool {
    let row_hex = format!("0x{row_addr:04x}");
    if row_hex.contains(query) {
        return true;
    }
    for col in 0..16 {
        let addr = row_addr + col;
        let addr_hex = format!("0x{addr:04x}");
        let addr_hex_short = format!("{addr:x}");
        let (name, desc) = describe_register(addr);
        if addr_hex.contains(query)
            || addr_hex_short == query
            || name.to_ascii_lowercase().contains(query)
            || desc.to_ascii_lowercase().contains(query)
        {
            return true;
        }
    }
    false
}
