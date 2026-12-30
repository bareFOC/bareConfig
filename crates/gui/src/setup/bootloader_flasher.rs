//! BareBoot (Katapult) Sector 0 Bootloader Flasher View.
//!
//! Handles Sector 0 Katapult bootloader deployment over UART, I2C, CAN, or SWD
//! with configurable Sector 15 NVM flash preservation.

use egui::{CornerRadius, Frame, Margin, RichText, Stroke, Ui, Vec2};
use bareconfig_core::engine::worker::{WorkerCommand, WorkerHandles};
use crate::icons;
use crate::theme::ThemeMode;

#[derive(Debug, Clone)]
pub struct BootloaderFlasherState {
    pub target_chip: String,
    pub bootloader_bin: String,
    pub transport: String,
    /// Static 7-bit address written to BareBoot's `BBADDR01` slot (`0x08..=0x77`).
    pub static_addr: u8,
    /// Host peripheral: I2C1/I2C2 (AF4/AF8) or I3C1/I3C2 (AF3).
    pub peripheral: String,
    pub preserve_nvm: bool,
    pub flash_in_progress: bool,
    pub logs: Vec<String>,
}

impl Default for BootloaderFlasherState {
    fn default() -> Self {
        Self {
            target_chip: "STM32H503".to_string(),
            bootloader_bin: "test-firmware/bootloaders/katapult_uart.bin".to_string(),
            transport: "UART (250000 baud)".to_string(),
            static_addr: 0x20,
            peripheral: "I2C2".to_string(),
            preserve_nvm: true,
            flash_in_progress: false,
            logs: vec![
                "[bootloader] BareBoot bootloader flasher ready".to_string(),
                "[bootloader] Partition: 0x08000000 - 0x08003FFF (16 KB) + 8 KB journal".to_string(),
            ],
        }
    }
}

pub fn render_bootloader_flasher(
    state: &mut BootloaderFlasherState,
    ui: &mut Ui,
    worker: &WorkerHandles,
    theme: &ThemeMode,
) {
    let bg_card = theme.bg_surface();
    let border_color = theme.border();
    let text_main = theme.text_primary();
    let text_muted = theme.text_muted();
    let accent_amber = theme.accent_bareboot();
    let success_color = theme.success();
    let warning_color = theme.warning();

    ui.vertical(|ui| {
        ui.horizontal(|ui| {
            icons::render_icon(ui, "bolt", 20.0, accent_amber);
            ui.add_space(6.0);
            ui.heading(
                RichText::new("BareBoot Katapult Flasher (Sector 0)")
                    .size(18.0)
                    .strong()
                    .color(text_main),
            );
        });
        ui.label(
            RichText::new("Deploy Katapult bootloader image to Sector 0 with NVM flash preservation controls.")
                .size(12.0)
                .color(text_muted),
        );
        ui.add_space(10.0);

        // Parameters Card
        Frame::new()
            .fill(bg_card)
            .stroke(Stroke::new(1.0, border_color))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(14))
            .show(ui, |ui| {
                ui.label(RichText::new("Katapult Image & Target Parameters").strong().color(text_main));
                ui.add_space(6.0);

                egui::Grid::new("bootloader_flash_grid")
                    .num_columns(2)
                    .spacing(Vec2::new(16.0, 8.0))
                    .show(ui, |ui| {
                        ui.label(RichText::new("Target Chip:").color(text_muted));
                        ui.text_edit_singleline(&mut state.target_chip);
                        ui.end_row();

                        ui.label(RichText::new("Bootloader Binary:").color(text_muted));
                        ui.text_edit_singleline(&mut state.bootloader_bin);
                        ui.end_row();

                        ui.label(RichText::new("Transport Mode:").color(text_muted));
                        egui::ComboBox::from_id_salt("bl_transport_cb")
                            .selected_text(&state.transport)
                            .show_ui(ui, |ui| {
                                for t in [
                                    "UART (250000 baud)",
                                    "UART Multibus (115200 boot, split segment)",
                                    "I2C2 (PB3/PB4 AF8, static)",
                                    "I2C1 (PB6/PB7 AF4, static)",
                                    "I3C2 (PB3/PB4 AF3, dynamic)",
                                    "I3C1 (PB6/PB7 AF3, dynamic)",
                                    "CAN Bus (1 Mbps)",
                                    "SWD (probe-rs)",
                                ] {
                                    if ui.selectable_value(&mut state.transport, t.to_string(), t).clicked() {
                                        if t.starts_with("I2C1") || t.starts_with("I3C1") {
                                            state.peripheral = if t.starts_with("I2C") { "I2C1" } else { "I3C1" }.to_string();
                                        } else if t.starts_with("I2C2") || t.starts_with("I3C2") {
                                            state.peripheral = if t.starts_with("I2C") { "I2C2" } else { "I3C2" }.to_string();
                                        }
                                    }
                                }
                            });
                        ui.end_row();

                        if state.transport.contains("I2C") {
                            ui.label(RichText::new("Static Address:").color(text_muted));
                            ui.horizontal(|ui| {
                                let mut addr = state.static_addr as i32;
                                if ui.add(egui::DragValue::new(&mut addr).range(0x08..=0x77).hexadecimal(2, false, true)).changed() {
                                    state.static_addr = addr as u8;
                                }
                                ui.label(RichText::new("7-bit, 0x08..=0x77").size(11.0).color(text_muted));
                            });
                            ui.end_row();

                            ui.label(RichText::new("Peripheral:").color(text_muted));
                            ui.label(RichText::new(&state.peripheral).monospace().color(text_main));
                            ui.end_row();
                        }
                    });

                    if state.transport.contains("Multibus") {
                        ui.add_space(6.0);
                        ui.label(
                            RichText::new(
                                "UART Multibus profile (protocol: uart-multibus): tx_pin = PB6 (node TX, GPIO-switched \
                                 floating/open-drain/push-pull), rx_pin = PB7 (host TX -> node RX). Also supports \
                                 protocol: uart-single-wire (data_pin HDSEL or tied tx_pin+rx_pin) and protocol: rs485 \
                                 (tx_pin+rx_pin+de_pin). Boot baud is always 115200; per-session addressing is volatile \
                                 (discovery + ASSIGN_ADDR) with (addr, baud) handed to the app via SoftResetMailbox \
                                 BUS_TYPE_UART_MULTIBUS. A solo node on a plain 3.3 V UART still flashes with stock raw \
                                 serial tools at 115200 (guarded dual-mode receiver). Use the App Flasher's segment scan \
                                 to enumerate/bind nodes before flashing.",
                            )
                            .size(10.0)
                            .color(text_muted),
                        );
                    }

                    if state.transport.contains("I2C") {
                        ui.add_space(6.0);
                        ui.label(
                            RichText::new(
                                "One compiled BareBoot binary is patched per joint: flash_bareboot_swd.py --addr \
                                 writes the address into the BBADDR01 magic flash slot before flashing Sectors 0-1. \
                                 On JumpToApp BareBoot passes node_id + BUS_TYPE_I2C through SoftResetMailbox so \
                                 BareFOC persists it to NVM and ACKs at this address after cold boot / brownout.",
                            )
                            .size(10.0)
                            .color(text_muted),
                        );
                    }

                ui.add_space(10.0);
                ui.separator();
                ui.add_space(10.0);

                // NVM preservation toggle
                ui.checkbox(
                    &mut state.preserve_nvm,
                    RichText::new("Preserve Persistent Settings (Sector 15 NVM)").strong().color(text_main),
                );

                let hint = if state.preserve_nvm {
                    "SAFE: Bootloader programs Sector 0 only. Calibration offsets and PID gains in Sector 15 remain intact."
                } else {
                    "WARNING: Sector 15 will be erased during full chip erase. Factory defaults will be restored on first boot."
                };
                let hint_col = if state.preserve_nvm { success_color } else { warning_color };
                ui.label(RichText::new(hint).size(11.0).color(hint_col));

                ui.add_space(12.0);

                // Action button
                let btn_text = if state.flash_in_progress {
                    "Flashing Bootloader..."
                } else {
                    "Flash Katapult Bootloader"
                };

                let flash_btn = egui::Button::new(
                    RichText::new(btn_text).size(13.0).strong().color(theme.primary_content()),
                )
                .fill(accent_amber)
                .stroke(Stroke::new(1.0, border_color))
                .corner_radius(CornerRadius::same(6));

                if ui.add(flash_btn).clicked() && !state.flash_in_progress {
                    state.flash_in_progress = true;
                    state.logs.push(format!("[flash] Initiating Katapult flash via {}", state.transport));
                    state.logs.push(format!("[flash] Binary: {}, preserve_nvm: {}", state.bootloader_bin, state.preserve_nvm));
                    if state.transport.contains("I2C") {
                        state.logs.push(format!(
                            "[flash] BBADDR01 patch: --addr 0x{:02X} on {}; mailbox handoff node_id + BUS_TYPE_I2C",
                            state.static_addr, state.peripheral
                        ));
                    }
                    if state.transport.contains("Multibus") {
                        state.logs.push(
                            "[flash] UART Multibus profile: 115200 boot tier, DOWN PB7 / UP PB6, mailbox BUS_TYPE_UART_MULTIBUS handoff".to_string(),
                        );
                    }

                    worker.send(WorkerCommand::MakeFlash {
                        manifest_path: "bareBoot/Cargo.toml".to_string(),
                        target_bin: Some(state.bootloader_bin.clone()),
                        preserve_nvm: state.preserve_nvm,
                        chip_name: state.target_chip.clone(),
                    });
                }
            });

        ui.add_space(10.0);

        // Build & Flash Log Console
        ui.label(RichText::new("Deployment Console:").strong().color(text_main));
        let log_h = (ui.available_height() - 16.0).max(140.0);
        Frame::new()
            .fill(theme.bg_base())
            .stroke(Stroke::new(1.0, border_color))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(8))
            .show(ui, |ui| {
                egui::ScrollArea::vertical()
                    .max_height(log_h)
                    .stick_to_bottom(true)
                    .show(ui, |ui| {
                        for line in &state.logs {
                            ui.label(RichText::new(line).monospace().size(11.0).color(text_muted));
                        }
                    });
            });
    });
}
