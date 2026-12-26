//! Makeflash and probe-rs runner panel with OTA Sector 15 NVM preservation.

use egui::{Color32, RichText, Ui};
use bareconfig_core::bsp::schema::BarefocBoardConfig;
use bareconfig_core::engine::worker::{WorkerCommand, WorkerHandles};

pub struct FlasherState {
    pub selected_board_name: String,
    pub preserve_nvm: bool,
    pub chip_name: String,
    pub active_node_id: u8,
    pub flash_in_progress: bool,
    pub status_message: String,
    pub build_logs: Vec<String>,
}

impl Default for FlasherState {
    fn default() -> Self {
        Self {
            selected_board_name: "miniata-stm32h5".to_string(),
            preserve_nvm: true, // Checked by default per OTA preservation requirement
            chip_name: "STM32H503KBUx".to_string(),
            active_node_id: 1,
            flash_in_progress: false,
            status_message: "Ready to compile and flash.".to_string(),
            build_logs: vec![
                "[pipeline] Initialized Makeflash runner".to_string(),
                "[pipeline] Katapult bootloader protocol active".to_string(),
            ],
        }
    }
}

pub fn render_flasher(
    state: &mut FlasherState,
    ui: &mut Ui,
    available_boards: &[BarefocBoardConfig],
    worker: &WorkerHandles,
) {
    ui.heading("Makeflash & Firmware Deploy");
    ui.add_space(4.0);

    egui::Frame::group(ui.style()).show(ui, |ui| {
        ui.label(RichText::new("Target Configuration:").strong());

        ui.horizontal(|ui| {
            ui.label("Board BSP:");
            egui::ComboBox::from_id_salt("flasher_board_combo")
                .selected_text(&state.selected_board_name)
                .show_ui(ui, |ui| {
                    for board in available_boards {
                        ui.selectable_value(
                            &mut state.selected_board_name,
                            board.board.name.clone(),
                            board.board.name.clone(),
                        );
                    }
                });
        });

        ui.horizontal(|ui| {
            ui.label("Chip Name:");
            ui.text_edit_singleline(&mut state.chip_name);
        });

        ui.add_space(6.0);
        ui.separator();
        ui.add_space(6.0);

        // Critical OTA preservation requirement checkbox
        ui.checkbox(
            &mut state.preserve_nvm,
            RichText::new("Preserve Calibration & Settings (Sector 15 NVM)").strong(),
        );

        let nvm_hint = if state.preserve_nvm {
            "SAFE: OTA updates only application sectors; motor electrical zero, direction, and PID gains remain preserved."
        } else {
            "WARNING: Factory Reset enabled. Sector 15 NVM will be cleared; firmware will load declared defaults from barefoc.cfg."
        };
        let hint_color = if state.preserve_nvm {
            Color32::from_rgb(40, 200, 120)
        } else {
            Color32::from_rgb(255, 160, 40)
        };
        ui.label(RichText::new(nvm_hint).size(11.0).color(hint_color));

        ui.add_space(8.0);
        ui.horizontal(|ui| {
            let btn_text = if state.flash_in_progress { "Flashing..." } else { "Run Makeflash Pipeline" };
            if ui.button(RichText::new(btn_text).color(Color32::WHITE).strong()).clicked() && !state.flash_in_progress {
                state.flash_in_progress = true;
                worker.send(WorkerCommand::MakeFlash {
                    manifest_path: "Cargo.toml".to_string(),
                    target_bin: None,
                    preserve_nvm: state.preserve_nvm,
                    chip_name: state.chip_name.clone(),
                });
            }

            // Export Live Settings to barefoc.cfg action
            if ui.button(RichText::new("Export Live Settings to barefoc.cfg").strong()).clicked() {
                let cfg_path = format!("bareFOC/examples/{}/barefoc.cfg", state.selected_board_name);
                #[cfg(target_arch = "wasm32")]
                {
                    let _ = bareconfig_core::bsp::discovery::trigger_browser_download(
                        "barefoc.cfg",
                        crate::setup::cfg_editor::DEFAULT_MINIATA_SAMPLE,
                    );
                }
                #[cfg(not(target_arch = "wasm32"))]
                worker.send(WorkerCommand::ExportLiveSettingsToCfg {
                    node_id: state.active_node_id,
                    bsp_name: state.selected_board_name.clone(),
                    cfg_path,
                });
            }
        });
    });

    ui.add_space(8.0);

    // Build and Flash Log Console
    ui.label(RichText::new("Build & Deploy Console:").strong());
    egui::Frame::new()
        .fill(Color32::from_rgb(18, 20, 24))
        .inner_margin(6.0)
        .show(ui, |ui| {
            egui::ScrollArea::vertical().max_height(140.0).stick_to_bottom(true).show(ui, |ui| {
                for line in &state.build_logs {
                    ui.label(RichText::new(line).monospace().size(11.0).color(Color32::from_rgb(190, 200, 215)));
                }
            });
        });
}
