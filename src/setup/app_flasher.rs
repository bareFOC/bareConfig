//! BareFOC Application Firmware Flasher View.
//!
//! Compiles and deploys BareFOC motor control application firmware to Sector 1+
//! with Sector 15 NVM calibration preservation and live build logs streaming.

use egui::{CornerRadius, Frame, Margin, RichText, Stroke, Ui, Vec2};
use crate::bsp::discovery::DiscoveredBoard;
use crate::bsp::schema::BarefocBoardConfig;
use crate::engine::worker::{WorkerCommand, WorkerHandles};
use crate::icons;
use crate::theme::ThemeMode;

#[derive(Debug, Clone)]
pub struct AppFlasherState {
    pub selected_board_name: String,
    pub chip_name: String,
    pub preserve_nvm: bool,
    pub flash_in_progress: bool,
    pub logs: Vec<String>,
}

impl Default for AppFlasherState {
    fn default() -> Self {
        Self {
            selected_board_name: "miniata-stm32h5".to_string(),
            chip_name: "STM32H503KBUx".to_string(),
            preserve_nvm: true, // Safe default per OTA specification
            flash_in_progress: false,
            logs: vec![
                "[build] BareFOC application compiler pipeline ready".to_string(),
                "[build] Target memory partition: Sector 1+ (0x08002000+)".to_string(),
            ],
        }
    }
}

pub fn render_app_flasher(
    state: &mut AppFlasherState,
    ui: &mut Ui,
    available_boards: &[BarefocBoardConfig],
    discovered_boards: &[DiscoveredBoard],
    worker: &WorkerHandles,
    theme: &ThemeMode,
) {
    let bg_card = theme.bg_surface();
    let border_color = theme.border();
    let text_main = theme.text_primary();
    let text_muted = theme.text_muted();
    let accent_cyan = theme.accent_barefoc();
    let success_color = theme.success();
    let warning_color = theme.warning();

    ui.vertical(|ui| {
        ui.horizontal(|ui| {
            icons::render_icon(ui, "cpu", 20.0, accent_cyan);
            ui.add_space(6.0);
            ui.heading(
                RichText::new("BareFOC Application Flasher (Sector 1+)")
                    .size(18.0)
                    .strong()
                    .color(text_main),
            );
        });
        ui.label(
            RichText::new("Compile and deploy BareFOC motor application firmware to Sector 1+.")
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
                ui.label(RichText::new("Application Target Configuration").strong().color(text_main));
                ui.add_space(6.0);

                egui::Grid::new("app_flash_grid")
                    .num_columns(2)
                    .spacing(Vec2::new(16.0, 8.0))
                    .show(ui, |ui| {
                        ui.label(RichText::new("Board BSP:").color(text_muted));
                        egui::ComboBox::from_id_salt("app_board_cb")
                            .selected_text(&state.selected_board_name)
                            .show_ui(ui, |ui| {
                                for b in available_boards {
                                    ui.selectable_value(
                                        &mut state.selected_board_name,
                                        b.board.name.clone(),
                                        b.board.name.clone(),
                                    );
                                }
                            });
                        ui.end_row();

                        ui.label(RichText::new("Target Chip:").color(text_muted));
                        ui.text_edit_singleline(&mut state.chip_name);
                        ui.end_row();
                    });

                ui.add_space(10.0);
                ui.separator();
                ui.add_space(10.0);

                // NVM preservation toggle
                ui.checkbox(
                    &mut state.preserve_nvm,
                    RichText::new("Preserve Motor Calibration (Sector 15 NVM)").strong().color(text_main),
                );

                let hint = if state.preserve_nvm {
                    "SAFE: Application updates only code sectors. Zero electrical angle, direction, and PID gains remain untouched."
                } else {
                    "WARNING: Sector 15 will be overwritten with defaults declared in barefoc.toml."
                };
                let hint_col = if state.preserve_nvm { success_color } else { warning_color };
                ui.label(RichText::new(hint).size(11.0).color(hint_col));

                ui.add_space(12.0);

                // Action buttons
                ui.horizontal(|ui| {
                    let btn_text = if state.flash_in_progress {
                        "Compiling & Flashing..."
                    } else {
                        "Run Makeflash Pipeline"
                    };

                    let flash_btn = egui::Button::new(
                        RichText::new(btn_text).size(13.0).strong().color(theme.primary_content()),
                    )
                    .fill(theme.primary())
                    .stroke(Stroke::new(1.0, border_color))
                    .corner_radius(CornerRadius::same(6));

                    if ui.add(flash_btn).clicked() && !state.flash_in_progress {
                        state.flash_in_progress = true;
                        state.logs.push(format!("[makeflash] Target board: {}", state.selected_board_name));
                        state.logs.push(format!("[makeflash] Chip: {}, preserve_nvm: {}", state.chip_name, state.preserve_nvm));

                        worker.send(WorkerCommand::MakeFlash {
                            manifest_path: "Cargo.toml".to_string(),
                            target_bin: None,
                            preserve_nvm: state.preserve_nvm,
                            chip_name: state.chip_name.clone(),
                        });
                    }

                    let export_btn = egui::Button::new(
                        RichText::new("Export Settings to TOML").size(12.0).color(text_main),
                    )
                    .fill(bg_card)
                    .stroke(Stroke::new(1.0, border_color))
                    .corner_radius(CornerRadius::same(6));

                    if ui.add(export_btn).clicked() {
                        let matched = discovered_boards
                            .iter()
                            .find(|b| b.config.board.name == state.selected_board_name);
                        let toml_path = matched
                            .and_then(|b| b.path.as_ref())
                            .map(|p| p.to_string_lossy().to_string())
                            .unwrap_or_else(|| format!("bareFOC/examples/{}/barefoc.toml", state.selected_board_name));
                        #[cfg(target_arch = "wasm32")]
                        {
                            let content = matched
                                .and_then(|b| b.raw_toml.as_deref())
                                .unwrap_or(crate::setup::toml_editor::DEFAULT_MINIATA_SAMPLE);
                            if let Err(err) = crate::bsp::discovery::trigger_browser_download("barefoc.toml", content) {
                                state.logs.push(format!("[export] Download failed: {err}"));
                            } else {
                                state.logs.push("[export] Triggered browser download of barefoc.toml".to_string());
                            }
                        }
                        #[cfg(not(target_arch = "wasm32"))]
                        {
                            state.logs.push(format!("[export] Exporting live settings to {toml_path}"));
                            worker.send(WorkerCommand::ExportLiveSettingsToToml {
                                node_id: 1,
                                bsp_name: state.selected_board_name.clone(),
                                toml_path,
                            });
                        }
                    }
                });
            });

        ui.add_space(10.0);

        // Build & Flash Log Console
        ui.label(RichText::new("Build & Flash Console:").strong().color(text_main));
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
