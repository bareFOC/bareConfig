//! 384-Byte / 512-Byte Control Table Hex Inspector with register decoding.

use egui::{CornerRadius, Frame, Margin, RichText, Stroke, Ui};
use crate::engine::registers::{
    self, describe_register, is_known_register, CONTROL_TABLE_SIZE,
};
use crate::engine::worker::{WorkerCommand, WorkerHandles};
use crate::theme::ThemeMode;
use crate::ui_kit;

pub struct HexInspectorState {
    pub table_bytes: Vec<u8>,
    pub selected_address: Option<u16>,
    pub search_query: String,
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
        }
    }
}

pub fn render_hex_inspector(
    state: &mut HexInspectorState,
    ui: &mut Ui,
    worker: &WorkerHandles,
    theme: &ThemeMode,
) {
    let content_w = ui.available_width().max(320.0);

    ui_kit::workspace_header(
        ui,
        theme,
        content_w,
        "clipboard-list",
        "Control Table",
        "Inspect the 512-byte Dynamixel/BareFOC register map with live value decoding.",
        None,
        |ui| {
            if ui_kit::primary_button(ui, theme, "Read 512B Table", true).clicked() {
                worker.send(WorkerCommand::ReadControlTable { node_id: 1 });
            }
            if state.selected_address.is_some()
                && ui_kit::secondary_button(ui, theme, "Clear Selection", true).clicked()
            {
                state.selected_address = None;
            }
        },
    );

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

        // Selected register details banner
        if let Some(addr) = state.selected_address {
            let (reg_name, reg_desc) = describe_register(addr);
            let val_u8 = state.table_bytes.get(addr as usize).copied().unwrap_or(0);
            let val_f32 = if (addr as usize) + 4 <= state.table_bytes.len() {
                let mut buf = [0u8; 4];
                buf.copy_from_slice(&state.table_bytes[addr as usize..addr as usize + 4]);
                f32::from_le_bytes(buf)
            } else {
                0.0
            };

            ui.add_space(8.0);
            Frame::new()
                .fill(theme.base_100())
                .stroke(Stroke::new(1.0, theme.base_300()))
                .corner_radius(CornerRadius::same(ui_kit::BTN_RADIUS))
                .inner_margin(Margin::symmetric(12, 8))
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
                        ui.label(
                            RichText::new(format!(
                                "Hex: 0x{val_u8:02X} · Dec: {val_u8} · f32: {val_f32:.4}"
                            ))
                            .monospace()
                            .size(11.5)
                            .color(theme.text_muted()),
                        );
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
