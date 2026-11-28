//! BareBoot (Katapult) Sector 0 Bootloader Flasher View.
//!
//! Handles Sector 0 Katapult bootloader deployment over UART, I2C, CAN, or SWD
//! with configurable Sector 15 NVM flash preservation.

use egui::{CornerRadius, Frame, Margin, RichText, Stroke, Ui, Vec2};
use crate::engine::worker::{WorkerCommand, WorkerHandles};
use crate::icons;
use crate::theme::ThemeMode;

#[derive(Debug, Clone)]
pub struct BootloaderFlasherState {
    pub target_chip: String,
    pub bootloader_bin: String,
    pub transport: String,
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
            preserve_nvm: true,
            flash_in_progress: false,
            logs: vec![
                "[bootloader] Katapult Sector 0 flasher ready".to_string(),
                "[bootloader] Target Sector 0: 0x08000000 - 0x08001FFF (8 KB)".to_string(),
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
                                for t in ["UART (250000 baud)", "I2C / I3C (0x30)", "CAN Bus (1 Mbps)", "SWD (probe-rs)"] {
                                    ui.selectable_value(&mut state.transport, t.to_string(), t);
                                }
                            });
                        ui.end_row();
                    });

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
