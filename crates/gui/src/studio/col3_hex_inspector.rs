//! 384-Byte / 512-Byte Control Table Hex Inspector with live register decoding & typed editing.

use egui::{CornerRadius, Frame, Margin, RichText, Stroke, Ui};
use bareconfig_core::engine::registers::{
    self, describe_register, is_known_register, CONTROL_TABLE_SIZE,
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
}

impl Default for HexInspectorState {
    fn default() -> Self {
        let mut table = vec![0u8; CONTROL_TABLE_SIZE];
        // Populate canonical landmarks
        table[registers::REG_MODEL_NUMBER as usize] = 0x00;
        table[registers::REG_MODEL_NUMBER as usize + 1] = 0x01; // Model = 0x0100
        table[registers::REG_FIRMWARE_VERSION as usize] = 0x01;
        table[registers::REG_PROTOCOL_VERSION as usize] = 0x02;
        table[registers::REG_BOARD_NODE_ID as usize] = 0x01;
        table[registers::REG_MOTOR0_POLE_PAIRS as usize] = 7;
        table[registers::REG_CURRENT_LIMIT as usize..registers::REG_CURRENT_LIMIT as usize + 4]
            .copy_from_slice(&2.0f32.to_le_bytes());
        table[registers::REG_VELOCITY_LIMIT as usize..registers::REG_VELOCITY_LIMIT as usize + 4]
            .copy_from_slice(&200.0f32.to_le_bytes());
        table[registers::REG_VOLTAGE_LIMIT as usize..registers::REG_VOLTAGE_LIMIT as usize + 4]
            .copy_from_slice(&12.0f32.to_le_bytes());
        table[registers::REG_POS_P_GAIN as usize..registers::REG_POS_P_GAIN as usize + 4]
            .copy_from_slice(&25.0f32.to_le_bytes());
        table[registers::REG_VEL_P_GAIN as usize..registers::REG_VEL_P_GAIN as usize + 4]
            .copy_from_slice(&0.25f32.to_le_bytes());
        table[registers::REG_VEL_I_GAIN as usize..registers::REG_VEL_I_GAIN as usize + 4]
            .copy_from_slice(&3.5f32.to_le_bytes());
        table[registers::REG_OPERATING_MODE as usize] = registers::OperatingMode::Position as u8;

        Self {
            table_bytes: table,
            selected_address: None,
            search_query: String::new(),
            edit_format: RegisterEditFormat::U8,
            edit_input: String::new(),
            edit_status: String::new(),
            edit_status_is_err: false,
        }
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

    ui_kit::workspace_header(
        ui,
        theme,
        content_w,
        "clipboard-list",
        &format!("Control Table · Node #{node_id}"),
        "Inspect and write the 512-byte Dynamixel/BareFOC register map with live typed decoding.",
        status_banner,
        |ui| {
            if ui_kit::primary_button(ui, theme, "Read 512B Table", true).clicked() {
                do_read_table = true;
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
        state.edit_status = format!("Requested 512B control table from Node #{node_id}");
        state.edit_status_is_err = false;
    }
    if do_clear_sel {
        state.selected_address = None;
        state.edit_status.clear();
    }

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
