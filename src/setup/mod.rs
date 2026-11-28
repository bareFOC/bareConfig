//! Sidebar-Driven Setup View for BareFOC and BareBoot.
//!
//! Supports two progressive-disclosure modes:
//! - `Beginner`: Guided 5-step zero-to-spin flow (Select Board -> Connect/Flash ->
//!   Sensor Check -> Align & Test Spin -> Save).
//! - `Advanced`: Full 5-page engineering setup suite (Board & Pins, Host Comm Bus,
//!   BareBoot Flasher, BareFOC Flasher, TOML Editor).

pub mod app_flasher;
pub mod board_pins;
pub mod bootloader_flasher;
pub mod host_comm;
pub mod toml_editor;

use egui::{Color32, CornerRadius, Frame, Margin, RichText, Stroke, Ui};
use crate::bsp::discovery::DiscoveredBoard;
use crate::bsp::schema::BarefocBoardConfig;
use crate::engine::transports::{AdapterKind, DetectedAdapter};
use crate::engine::worker::{TransportConfig, WorkerCommand, WorkerHandles};
use crate::home::ExperienceMode;
use crate::icons;
use crate::theme::ThemeMode;

pub use app_flasher::AppFlasherState;
pub use bootloader_flasher::BootloaderFlasherState;
pub use host_comm::HostCommSettings;
pub use toml_editor::TomlEditorState;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SetupPage {
    #[default]
    BoardPins,
    HostComm,
    BareBootFlasher,
    BareFocFlasher,
    TomlConfig,
}

#[derive(Debug, Clone, Default)]
pub struct SetupState {
    pub active_page: SetupPage,
    pub guided_step: usize,
    pub host_comm: HostCommSettings,
    pub bootloader_flasher: BootloaderFlasherState,
    pub app_flasher: AppFlasherState,
    pub toml_editor: TomlEditorState,
    pub selected_bsp_name: String,
    pub beginner_test_spinning: bool,
}

impl SetupState {
    #[allow(clippy::too_many_arguments)]
    pub fn render(
        &mut self,
        ui: &mut Ui,
        available_boards: &[BarefocBoardConfig],
        discovered_boards: &[DiscoveredBoard],
        detected_adapters: &[DetectedAdapter],
        worker: &WorkerHandles,
        theme: &ThemeMode,
        is_bareboot_mode: bool,
        experience: ExperienceMode,
        live_angle_rad: f32,
        is_connected: bool,
        align_complete: bool,
        align_message: &str,
    ) {
        if experience == ExperienceMode::Beginner && self.active_page != SetupPage::TomlConfig {
            self.render_beginner_guided_flow(
                ui,
                discovered_boards,
                detected_adapters,
                worker,
                theme,
                live_angle_rad,
                is_connected,
                align_complete,
                align_message,
            );
            return;
        }

        let bg_card = theme.bg_surface();
        let border_color = theme.border();
        let text_main = theme.text_primary();
        let text_muted = theme.text_muted();
        let accent_cyan = theme.accent_barefoc();
        let accent_amber = theme.accent_bareboot();

        ui.horizontal(|ui| {
            // =================================================================
            // LEFT SETUP SIDEBAR (Width: 210px)
            // =================================================================
            Frame::new()
                .fill(bg_card)
                .stroke(Stroke::new(1.0, border_color))
                .corner_radius(CornerRadius::same(8))
                .inner_margin(Margin::symmetric(8, 12))
                .show(ui, |ui| {
                    ui.set_width(210.0);
                    ui.vertical(|ui| {
                        let header_title = if is_bareboot_mode { "BareBOOT Setup" } else { "BareFOC Setup" };
                        let header_color = if is_bareboot_mode { accent_amber } else { accent_cyan };
                        let header_icon = if is_bareboot_mode { "bolt" } else { "cpu" };

                        ui.horizontal(|ui| {
                            icons::render_icon(ui, header_icon, 18.0, header_color);
                            ui.add_space(4.0);
                            ui.label(RichText::new(header_title).size(14.0).strong().color(header_color));
                        });
                        ui.add_space(10.0);
                        ui.separator();
                        ui.add_space(8.0);

                        if experience == ExperienceMode::Beginner {
                            if ui.button("< Back to Guided Setup").clicked() {
                                self.active_page = SetupPage::BoardPins;
                            }
                            ui.add_space(8.0);
                        }

                        let nav_items: &[(SetupPage, &str, &str)] = &[
                            (SetupPage::BoardPins, "Board & Pins", "cpu"),
                            (SetupPage::HostComm, "Host Comm Bus", "link"),
                            (SetupPage::BareBootFlasher, "BareBoot Flasher", "bolt"),
                            (SetupPage::BareFocFlasher, "BareFOC Flasher", "cpu"),
                            (SetupPage::TomlConfig, "TOML Editor", "document-text"),
                        ];

                        for (page, title, icon_name) in nav_items {
                            let is_active = self.active_page == *page;
                            let btn_fill = if is_active { theme.primary() } else { Color32::TRANSPARENT };
                            let btn_text_color = if is_active { Color32::WHITE } else { text_main };
                            let icon_tint = if is_active { Color32::WHITE } else { text_muted };

                            let btn = egui::Button::new(
                                RichText::new(format!("  {title}"))
                                    .size(12.0)
                                    .strong()
                                    .color(btn_text_color),
                            )
                            .fill(btn_fill)
                            .stroke(Stroke::new(1.0, if is_active { border_color } else { Color32::TRANSPARENT }))
                            .corner_radius(CornerRadius::same(6));

                            ui.horizontal(|ui| {
                                icons::render_icon(ui, icon_name, 16.0, icon_tint);
                                if ui.add_sized([170.0, 26.0], btn).clicked() {
                                    self.active_page = *page;
                                }
                            });
                            ui.add_space(4.0);
                        }
                    });
                });

            ui.add_space(10.0);

            // =================================================================
            // RIGHT ACTIVE SETUP PAGE
            // =================================================================
            let selected_board = available_boards.iter().find(|b| {
                b.board.name == self.selected_bsp_name || b.board.name.contains(&self.selected_bsp_name)
            });

            Frame::new()
                .fill(theme.bg_base())
                .inner_margin(Margin::same(4))
                .show(ui, |ui| {
                    match self.active_page {
                        SetupPage::BoardPins => {
                            board_pins::render_board_pins(ui, selected_board, theme);
                        }
                        SetupPage::HostComm => {
                            host_comm::render_host_comm(ui, &mut self.host_comm, theme);
                        }
                        SetupPage::BareBootFlasher => {
                            bootloader_flasher::render_bootloader_flasher(
                                &mut self.bootloader_flasher,
                                ui,
                                worker,
                                theme,
                            );
                        }
                        SetupPage::BareFocFlasher => {
                            app_flasher::render_app_flasher(
                                &mut self.app_flasher,
                                ui,
                                available_boards,
                                discovered_boards,
                                worker,
                                theme,
                            );
                        }
                        SetupPage::TomlConfig => {
                            toml_editor::render_toml_editor(
                                &mut self.toml_editor,
                                ui,
                                theme,
                                discovered_boards,
                            );
                        }
                    }
                });
        });
    }

    #[allow(clippy::too_many_arguments)]
    fn render_beginner_guided_flow(
        &mut self,
        ui: &mut Ui,
        discovered_boards: &[DiscoveredBoard],
        detected_adapters: &[DetectedAdapter],
        worker: &WorkerHandles,
        theme: &ThemeMode,
        live_angle_rad: f32,
        is_connected: bool,
        align_complete: bool,
        align_message: &str,
    ) {
        let bg_card = theme.bg_surface();
        let border_color = theme.border();
        let text_main = theme.text_primary();
        let text_muted = theme.text_muted();
        let accent_cyan = theme.accent_barefoc();
        let success_color = theme.success();

        let steps = [
            "1. Select Board",
            "2. Connect & Flash",
            "3. Sensor Check",
            "4. Align & Test Spin",
            "5. Save",
        ];

        ui.vertical(|ui| {
            // Stepper Header
            Frame::new()
                .fill(bg_card)
                .stroke(Stroke::new(1.0, border_color))
                .corner_radius(CornerRadius::same(8))
                .inner_margin(Margin::symmetric(12, 10))
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        for (idx, label) in steps.iter().enumerate() {
                            let active = self.guided_step == idx;
                            let done = idx < self.guided_step;
                            let col = if active {
                                Color32::WHITE
                            } else if done {
                                success_color
                            } else {
                                text_muted
                            };
                            let fill = if active { theme.primary() } else { theme.bg_base() };
                            let btn = egui::Button::new(RichText::new(*label).size(12.0).strong().color(col))
                                .fill(fill)
                                .stroke(Stroke::new(1.0, border_color))
                                .corner_radius(CornerRadius::same(6));
                            if ui.add(btn).clicked() {
                                self.guided_step = idx;
                            }
                            if idx + 1 < steps.len() {
                                ui.label(RichText::new(">").color(text_muted));
                            }
                        }
                    });
                });

            ui.add_space(10.0);

            // Step Content
            Frame::new()
                .fill(bg_card)
                .stroke(Stroke::new(1.0, border_color))
                .corner_radius(CornerRadius::same(8))
                .inner_margin(Margin::same(16))
                .show(ui, |ui| {
                    match self.guided_step {
                        0 => {
                            ui.heading(RichText::new("Step 1: Select Your Motor Board").color(text_main));
                            ui.label(RichText::new("Pick the board preset matching your hardware. Settings are loaded from bareFOC/examples/.").color(text_muted));
                            ui.add_space(8.0);
                            for entry in discovered_boards {
                                let name = &entry.config.board.name;
                                let selected = self.selected_bsp_name == *name;
                                ui.horizontal(|ui| {
                                    if ui.radio(selected, format!("{} ({}) - {}", name, entry.config.board.mcu, entry.config.board.description)).clicked() {
                                        self.selected_bsp_name = name.clone();
                                        if let Some(path) = &entry.path {
                                            let _ = self.toml_editor.load_file(&path.to_string_lossy());
                                        }
                                    }
                                });
                            }
                        }
                        1 => {
                            ui.heading(RichText::new("Step 2: Connect & Flash Firmware").color(text_main));
                            ui.label(RichText::new("Choose an auto-detected USB adapter or SWD programmer, connect, and optionally flash firmware.").color(text_muted));
                            ui.add_space(8.0);

                            if detected_adapters.is_empty() {
                                ui.label(RichText::new("No physical adapters found. You can test with the built-in Simulator:").color(text_muted));
                                if ui.button("Connect to Simulator").clicked() {
                                    worker.send(WorkerCommand::Connect(TransportConfig::Simulated { node_id: 1 }));
                                }
                            } else {
                                for adapter in detected_adapters {
                                    if ui.button(format!("Connect: {}", adapter.label)).clicked() {
                                        let cfg = match adapter.kind {
                                            AdapterKind::Serial => TransportConfig::Serial { port: adapter.path_or_id.clone(), baud: 250000 },
                                            AdapterKind::I2c => TransportConfig::I2c { bus: adapter.path_or_id.clone(), address: 0x40 },
                                            AdapterKind::I3c => TransportConfig::I3c { bus: adapter.path_or_id.clone(), address: 0x40 },
                                            AdapterKind::Can => TransportConfig::Can { interface: adapter.path_or_id.clone(), bitrate: 1_000_000 },
                                            AdapterKind::ProbeRs => TransportConfig::ProbeRs { chip: "stm32h503kbu6".to_string(), probe_selector: Some(adapter.path_or_id.clone()) },
                                        };
                                        worker.send(WorkerCommand::Connect(cfg));
                                    }
                                }
                            }

                            ui.add_space(8.0);
                            ui.label(
                                RichText::new(if is_connected { "Status: Connected" } else { "Status: Not Connected" })
                                    .strong()
                                    .color(if is_connected { success_color } else { text_muted }),
                            );

                            ui.add_space(8.0);
                            if ui.button("Flash Firmware (MakeFlash)").clicked() {
                                let chip = discovered_boards
                                    .iter()
                                    .find(|b| b.config.board.name == self.selected_bsp_name)
                                    .map(|b| b.config.board.mcu.clone())
                                    .unwrap_or_else(|| "stm32h503kbu6".to_string());
                                worker.send(WorkerCommand::MakeFlash {
                                    manifest_path: "bareFOC/Cargo.toml".to_string(),
                                    target_bin: None,
                                    preserve_nvm: true,
                                    chip_name: chip,
                                });
                            }
                        }
                        2 => {
                            ui.heading(RichText::new("Step 3: Sensor Check").color(text_main));
                            ui.label(RichText::new("Rotate the motor shaft by hand and verify that the angle readout changes smoothly.").color(text_muted));
                            ui.add_space(10.0);
                            let deg = live_angle_rad.to_degrees().rem_euclid(360.0);
                            ui.label(RichText::new(format!("Live Rotor Angle: {deg:.1} deg ({live_angle_rad:.3} rad)")).size(18.0).strong().color(accent_cyan));
                        }
                        3 => {
                            ui.heading(RichText::new("Step 4: Auto-Align & Safe Test Spin").color(text_main));
                            ui.label(RichText::new("Run automatic electrical zero alignment, then test-spin the motor at a safe low speed.").color(text_muted));
                            ui.add_space(8.0);
                            ui.horizontal(|ui| {
                                if ui.button("Auto-Align Motor").clicked() {
                                    worker.send(WorkerCommand::TriggerElectricalAlignment { node_id: 1 });
                                }
                                if ui.button(if self.beginner_test_spinning { "Stop Motor" } else { "Test Spin (5 rad/s)" }).clicked() {
                                    self.beginner_test_spinning = !self.beginner_test_spinning;
                                    if self.beginner_test_spinning {
                                        worker.send(WorkerCommand::SetTorqueEnable { node_id: 1, enable: true });
                                        worker.send(WorkerCommand::SetGoalVelocity { node_id: 1, velocity: 5.0 });
                                    } else {
                                        worker.send(WorkerCommand::SetGoalVelocity { node_id: 1, velocity: 0.0 });
                                        worker.send(WorkerCommand::SetTorqueEnable { node_id: 1, enable: false });
                                    }
                                }
                            });
                            if align_complete {
                                ui.add_space(6.0);
                                ui.label(RichText::new(align_message).color(success_color));
                            }
                        }
                        _ => {
                            ui.heading(RichText::new("Step 5: Save Settings").color(text_main));
                            ui.label(RichText::new("Save calibration to the board's flash memory and export tuned settings back to barefoc.toml.").color(text_muted));
                            ui.add_space(8.0);
                            ui.horizontal(|ui| {
                                if ui.button("Save to Board Flash (NVM)").clicked() {
                                    worker.send(WorkerCommand::CommitSector15Nvm { node_id: 1 });
                                }
                                if ui.button("Save to barefoc.toml").clicked() {
                                    worker.send(WorkerCommand::ExportLiveSettingsToToml {
                                        node_id: 1,
                                        bsp_name: self.selected_bsp_name.clone(),
                                        toml_path: self.toml_editor.file_path.clone(),
                                    });
                                }
                            });
                        }
                    }

                    ui.add_space(16.0);
                    ui.separator();
                    ui.add_space(6.0);
                    ui.horizontal(|ui| {
                        if self.guided_step > 0 && ui.button("< Back").clicked() {
                            self.guided_step -= 1;
                        }
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if self.guided_step + 1 < steps.len() && ui.button("Next >").clicked() {
                                self.guided_step += 1;
                            }
                        });
                    });
                });
        });
    }
}
