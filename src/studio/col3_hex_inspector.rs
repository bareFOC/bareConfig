//! 384-Byte / 512-Byte Control Table Hex Inspector with register decoding.

use egui::{RichText, Ui};
use crate::engine::registers::{
    self, describe_register, is_known_register, CONTROL_TABLE_SIZE,
};
use crate::engine::worker::{WorkerCommand, WorkerHandles};
use crate::theme::ThemeMode;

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
    ui.heading("Control Table Hex Inspector");

    ui.horizontal_wrapped(|ui| {
        if ui.add_sized([155.0, 34.0], egui::Button::new("Read Full 512B Table")).clicked() {
            worker.send(WorkerCommand::ReadControlTable { node_id: 1 });
        }
        ui.label("Search:");
        ui.text_edit_singleline(&mut state.search_query);
    });

    ui.add_space(6.0);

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

        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new(format!("Address 0x{addr:04X}:")).strong().color(theme.info()));
                ui.label(RichText::new(format!("{reg_name} ({reg_desc})")).strong());
                ui.label(format!("Hex: 0x{val_u8:02X} | Dec: {val_u8} | f32: {val_f32:.4}"));
            });
        });
        ui.add_space(4.0);
    }

    let query = state.search_query.trim().to_ascii_lowercase();
    let scroll_h = (ui.available_height() - 16.0).max(200.0);

    // Hex rows table
    egui::ScrollArea::vertical().max_height(scroll_h).show(ui, |ui| {
        let total_rows = (state.table_bytes.len() + 15) / 16;
        for row in 0..total_rows {
            let row_addr = (row * 16) as u16;
            if !query.is_empty() && !row_matches_query(row_addr, &query) {
                continue;
            }

            ui.horizontal(|ui| {
                // Address offset
                ui.label(RichText::new(format!("0x{row_addr:04X}")).monospace().color(theme.text_muted()));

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

                        let text = RichText::new(format!("{byte:02X}")).monospace().color(color);
                        if ui.add(egui::Label::new(text).sense(egui::Sense::click())).clicked() {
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
