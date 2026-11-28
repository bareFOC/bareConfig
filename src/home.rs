//! Sidebar-Driven Home Hub for bareConfig Workbench.
//!
//! Dynamically populates board presets from `bareFOC/examples/*/barefoc.toml`
//! (via `BspDiscovery`) and auto-detected adapters/probes, with progressive
//! disclosure between `Beginner` and `Advanced` experience modes.

use egui::{Color32, CornerRadius, Frame, Margin, RichText, Stroke, Ui, Vec2};
use crate::bsp::discovery::DiscoveredBoard;
use crate::engine::transports::{AdapterKind, DetectedAdapter};
use crate::icons;
use crate::theme::ThemeMode;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ExperienceMode {
    #[default]
    Beginner,
    Advanced,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum WorkspaceMode {
    #[default]
    BarefocMotor,
    BarebootBootloader,
}

pub enum HomeAction {
    None,
    RefreshAdapters,
    SyncFromGithub,
    Connect { transport: usize, port: String, baud: u32 },
    OpenBarefocProject { toml_path: String },
    OpenBarebootTarget { toml_path: String },
    OpenBoardToml {
        toml_path: Option<String>,
        raw_toml: Option<String>,
        board_name: String,
    },
    LaunchSetup { board_id: Option<String>, step: Option<usize> },
    LaunchStudio,
    NewProject { is_bareboot: bool, name: String, chip: String },
}

pub struct HomeState {
    pub mode: WorkspaceMode,
    pub selected_port: String,
    pub selected_baud: u32,
    /// 0 = Simulation, 1 = UART Serial, 2 = I2C Bus, 3 = I3C Bus, 4 = CAN Bus, 5 = probe-rs SWD
    pub selected_transport: usize,

    pub new_project_modal_open: bool,
    pub new_project_is_bareboot: bool,
    pub new_project_name: String,
    pub new_project_chip: String,
    pub new_project_driver: String,
    pub new_project_sensor: String,
    pub new_project_bus: String,
}

impl Default for HomeState {
    fn default() -> Self {
        Self {
            mode: WorkspaceMode::BarefocMotor,
            selected_port: "/dev/ttyACM0".to_string(),
            selected_baud: 250000,
            selected_transport: 1,

            new_project_modal_open: false,
            new_project_is_bareboot: false,
            new_project_name: "my_custom_actuator".to_string(),
            new_project_chip: "STM32H503".to_string(),
            new_project_driver: "DRV8311H".to_string(),
            new_project_sensor: "MT6701 SSI".to_string(),
            new_project_bus: "UART (250000 baud)".to_string(),
        }
    }
}

impl HomeState {
    /// Renders the sidebar-driven Home Hub.
    pub fn render(
        &mut self,
        ui: &mut Ui,
        theme: &ThemeMode,
        experience: ExperienceMode,
        discovered_boards: &[DiscoveredBoard],
        detected_adapters: &[DetectedAdapter],
        github_syncing: bool,
    ) -> HomeAction {
        let mut action = HomeAction::None;

        let bg_card = theme.bg_surface();
        let border_subtle = theme.border();
        let text_main = theme.text_primary();
        let text_muted = theme.text_muted();
        let accent_cyan = theme.accent_barefoc();
        let accent_amber = theme.accent_bareboot();

        ui.horizontal(|ui| {
            // =================================================================
            // 1. LEFT HOME HUB SIDEBAR (Width: 260px)
            // =================================================================
            Frame::new()
                .fill(bg_card)
                .stroke(Stroke::new(1.0, border_subtle))
                .corner_radius(CornerRadius::same(8))
                .inner_margin(Margin::same(12))
                .show(ui, |ui| {
                    ui.set_width(260.0);
                    ui.vertical(|ui| {
                        ui.horizontal(|ui| {
                            icons::render_icon(ui, "cpu", 20.0, accent_cyan);
                            ui.add_space(4.0);
                            ui.heading(
                                RichText::new("bareConfig Hub")
                                    .size(16.0)
                                    .strong()
                                    .color(text_main),
                            );
                        });
                        let subtitle = match experience {
                            ExperienceMode::Beginner => "Guided Motor Setup & Calibration",
                            ExperienceMode::Advanced => "Unified Motor Studio & Bootloader",
                        };
                        ui.label(RichText::new(subtitle).size(11.0).color(text_muted));

                        ui.add_space(10.0);
                        ui.separator();
                        ui.add_space(10.0);

                        // -----------------------------------------------------
                        // Quick Connection Section
                        // -----------------------------------------------------
                        ui.horizontal(|ui| {
                            icons::render_icon(ui, "link", 15.0, accent_cyan);
                            ui.add_space(4.0);
                            ui.label(
                                RichText::new(if experience == ExperienceMode::Beginner {
                                    "Connect Your Hardware"
                                } else {
                                    "Quick Connection"
                                })
                                .size(13.0)
                                .strong()
                                .color(text_main),
                            );
                        });
                        ui.add_space(6.0);

                        // Auto-detected adapters quick picker
                        ui.horizontal(|ui| {
                            ui.label(RichText::new("Detected Devices:").size(11.0).color(text_muted));
                            if ui.small_button("Refresh").clicked() {
                                action = HomeAction::RefreshAdapters;
                            }
                        });
                        if detected_adapters.is_empty() {
                            ui.label(
                                RichText::new("No physical USB/SWD adapters detected (Simulation ready).")
                                    .size(10.0)
                                    .color(text_muted),
                            );
                        } else {
                            for adapter in detected_adapters.iter().take(4) {
                                if ui.selectable_label(self.selected_port == adapter.path_or_id, &adapter.label).clicked() {
                                    self.selected_port = adapter.path_or_id.clone();
                                    self.selected_transport = match adapter.kind {
                                        AdapterKind::Serial => 1,
                                        AdapterKind::I2c => 2,
                                        AdapterKind::I3c => 3,
                                        AdapterKind::Can => 4,
                                        AdapterKind::ProbeRs => 5,
                                    };
                                }
                            }
                        }

                        ui.add_space(6.0);
                        ui.label(RichText::new("Connection Type:").size(11.0).color(text_muted));
                        egui::ComboBox::from_id_salt("home_quick_transport_cb")
                            .selected_text(match self.selected_transport {
                                0 => "Simulation (Offline Demo)",
                                1 => "USB Serial (UART)",
                                2 => "I2C Bus",
                                3 => "I3C Bus",
                                4 => "CAN Bus",
                                5 => "SWD Programmer (probe-rs)",
                                _ => "Unknown",
                            })
                            .width(230.0)
                            .show_ui(ui, |ui| {
                                ui.selectable_value(&mut self.selected_transport, 0, "Simulation (Offline Demo)");
                                ui.selectable_value(&mut self.selected_transport, 1, "USB Serial (UART)");
                                ui.selectable_value(&mut self.selected_transport, 2, "I2C Bus");
                                ui.selectable_value(&mut self.selected_transport, 3, "I3C Bus");
                                ui.selectable_value(&mut self.selected_transport, 4, "CAN Bus");
                                ui.selectable_value(&mut self.selected_transport, 5, "SWD Programmer (probe-rs)");
                            });

                        if self.selected_transport != 0 {
                            ui.add_space(4.0);
                            let port_label = match self.selected_transport {
                                1 => "Serial Port:",
                                2 => "I2C Bus Device:",
                                3 => "I3C Bus Device:",
                                4 => "CAN Interface:",
                                _ => "Target Chip / Probe:",
                            };
                            ui.label(RichText::new(port_label).size(11.0).color(text_muted));
                            ui.add(egui::TextEdit::singleline(&mut self.selected_port).desired_width(230.0));
                        }

                        if self.selected_transport == 1 {
                            ui.add_space(4.0);
                            ui.label(RichText::new("Baud Rate:").size(11.0).color(text_muted));
                            egui::ComboBox::from_id_salt("home_quick_baud_cb")
                                .selected_text(format!("{} baud", self.selected_baud))
                                .width(230.0)
                                .show_ui(ui, |ui| {
                                    for b in [115200, 250000, 500000, 921600, 1000000, 2000000] {
                                        ui.selectable_value(&mut self.selected_baud, b, format!("{b} baud"));
                                    }
                                });
                        }

                        ui.add_space(8.0);
                        let connect_btn = egui::Button::new(
                            RichText::new("  Connect")
                                .size(12.0)
                                .strong()
                                .color(Color32::WHITE),
                        )
                        .fill(theme.primary())
                        .stroke(Stroke::new(1.0, border_subtle))
                        .corner_radius(CornerRadius::same(6));

                        ui.horizontal(|ui| {
                            icons::render_icon(ui, "bolt", 16.0, accent_cyan);
                            if ui.add_sized([220.0, 28.0], connect_btn).clicked() {
                                action = HomeAction::Connect {
                                    transport: self.selected_transport,
                                    port: self.selected_port.clone(),
                                    baud: self.selected_baud,
                                };
                            }
                        });

                        ui.add_space(14.0);
                        ui.separator();
                        ui.add_space(10.0);

                        // -----------------------------------------------------
                        // Project Shortcuts Section
                        // -----------------------------------------------------
                        ui.label(
                            RichText::new("Actions")
                                .size(13.0)
                                .strong()
                                .color(text_main),
                        );
                        ui.add_space(6.0);

                        let guided_btn = egui::Button::new(
                            RichText::new("  5-Step Guided Setup")
                                .size(12.0)
                                .color(text_main),
                        )
                        .fill(theme.bg_base())
                        .stroke(Stroke::new(1.0, border_subtle))
                        .corner_radius(CornerRadius::same(6));

                        ui.horizontal(|ui| {
                            icons::render_icon(ui, "check-circle", 16.0, accent_cyan);
                            if ui.add_sized([220.0, 26.0], guided_btn).clicked() {
                                action = HomeAction::LaunchSetup {
                                    board_id: discovered_boards.first().map(|b| b.config.board.name.clone()),
                                    step: Some(0),
                                };
                            }
                        });

                        ui.add_space(4.0);

                        let new_foc_btn = egui::Button::new(
                            RichText::new("  New Board Config")
                                .size(12.0)
                                .color(text_main),
                        )
                        .fill(theme.bg_base())
                        .stroke(Stroke::new(1.0, border_subtle))
                        .corner_radius(CornerRadius::same(6));

                        ui.horizontal(|ui| {
                            icons::render_icon(ui, "cpu", 16.0, accent_cyan);
                            if ui.add_sized([220.0, 26.0], new_foc_btn).clicked() {
                                self.new_project_is_bareboot = false;
                                self.new_project_modal_open = true;
                            }
                        });

                        if experience == ExperienceMode::Advanced {
                            ui.add_space(4.0);

                            let new_boot_btn = egui::Button::new(
                                RichText::new("  New BareBOOT Target")
                                    .size(12.0)
                                    .color(text_main),
                            )
                            .fill(theme.bg_base())
                            .stroke(Stroke::new(1.0, border_subtle))
                            .corner_radius(CornerRadius::same(6));

                            ui.horizontal(|ui| {
                                icons::render_icon(ui, "bolt", 16.0, accent_amber);
                                if ui.add_sized([220.0, 26.0], new_boot_btn).clicked() {
                                    self.new_project_is_bareboot = true;
                                    self.new_project_modal_open = true;
                                }
                            });

                            ui.add_space(14.0);
                            ui.separator();
                            ui.add_space(8.0);
                            ui.label(
                                RichText::new("Workspace Mode:")
                                    .size(11.0)
                                    .strong()
                                    .color(text_muted),
                            );
                            ui.add_space(4.0);

                            let foc_active = self.mode == WorkspaceMode::BarefocMotor;
                            let boot_active = self.mode == WorkspaceMode::BarebootBootloader;

                            let foc_mode_btn = egui::Button::new(
                                RichText::new("  BareFOC Mode")
                                    .size(11.0)
                                    .strong()
                                    .color(if foc_active { Color32::WHITE } else { text_main }),
                            )
                            .fill(if foc_active { accent_cyan } else { theme.bg_base() })
                            .stroke(Stroke::new(1.0, border_subtle))
                            .corner_radius(CornerRadius::same(6));

                            ui.horizontal(|ui| {
                                icons::render_icon(ui, "cpu", 14.0, if foc_active { Color32::WHITE } else { accent_cyan });
                                if ui.add_sized([220.0, 26.0], foc_mode_btn).clicked() {
                                    self.mode = WorkspaceMode::BarefocMotor;
                                }
                            });

                            ui.add_space(4.0);

                            let boot_mode_btn = egui::Button::new(
                                RichText::new("  BareBOOT Mode")
                                    .size(11.0)
                                    .strong()
                                    .color(if boot_active { Color32::WHITE } else { text_main }),
                            )
                            .fill(if boot_active { accent_amber } else { theme.bg_base() })
                            .stroke(Stroke::new(1.0, border_subtle))
                            .corner_radius(CornerRadius::same(6));

                            ui.horizontal(|ui| {
                                icons::render_icon(ui, "bolt", 14.0, if boot_active { Color32::WHITE } else { accent_amber });
                                if ui.add_sized([220.0, 26.0], boot_mode_btn).clicked() {
                                    self.mode = WorkspaceMode::BarebootBootloader;
                                }
                            });
                        }
                    });
                });

            ui.add_space(10.0);

            // =================================================================
            // 2. MAIN WORKSPACE CONTENT (Right)
            // =================================================================
            egui::ScrollArea::vertical()
                .auto_shrink([false, false])
                .show(ui, |ui| {
                    ui.vertical(|ui| {
                        ui.horizontal(|ui| {
                            icons::render_icon(ui, "cpu", 22.0, accent_cyan);
                            ui.add_space(6.0);
                            ui.heading(
                                RichText::new(if experience == ExperienceMode::Beginner {
                                    "Choose Your Motor Board"
                                } else {
                                    "Discovered BareFOC Boards & Examples"
                                })
                                .size(20.0)
                                .strong()
                                .color(text_main),
                            );
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                let sync_label = if github_syncing {
                                    "Syncing..."
                                } else {
                                    "Sync from GitHub"
                                };
                                let sync_btn = egui::Button::new(
                                    RichText::new(sync_label).size(11.0).color(text_main),
                                )
                                .fill(bg_card)
                                .stroke(Stroke::new(1.0, border_subtle))
                                .corner_radius(CornerRadius::same(6));
                                if ui.add_enabled(!github_syncing, sync_btn).clicked() {
                                    action = HomeAction::SyncFromGithub;
                                }
                            });
                        });
                        ui.label(
                            RichText::new("Board presets are discovered dynamically from bareFOC/examples/*/barefoc.toml.")
                                .size(12.0)
                                .color(text_muted),
                        );

                        ui.add_space(12.0);

                        if discovered_boards.is_empty() {
                            ui.label(RichText::new("No boards discovered.").color(text_muted));
                        }

                        for entry in discovered_boards {
                            let cfg = &entry.config;
                            let driver_str = cfg
                                .primary_gate_driver()
                                .map(|(_, g)| g.driver_type.as_str())
                                .unwrap_or("none");
                            let sensor_str = cfg
                                .primary_sensor()
                                .and_then(|(_, s)| s.sensor_type.as_deref())
                                .unwrap_or("none");
                            let path_str = entry
                                .path
                                .as_ref()
                                .map(|p| p.to_string_lossy().to_string())
                                .unwrap_or_default();

                            Frame::new()
                                .fill(bg_card)
                                .stroke(Stroke::new(1.0, border_subtle))
                                .corner_radius(CornerRadius::same(8))
                                .inner_margin(Margin::same(12))
                                .show(ui, |ui| {
                                    ui.horizontal(|ui| {
                                        icons::render_icon(ui, "cpu", 20.0, accent_cyan);
                                        ui.add_space(6.0);
                                        ui.vertical(|ui| {
                                            ui.horizontal(|ui| {
                                                ui.label(RichText::new(&cfg.board.name).size(14.0).strong().color(text_main));
                                                ui.label(
                                                    RichText::new(format!("[ {} ]", cfg.board.mcu))
                                                        .size(11.0)
                                                        .strong()
                                                        .color(accent_cyan),
                                                );
                                            });
                                            ui.label(RichText::new(&cfg.board.description).size(11.0).color(text_muted));
                                            ui.label(
                                                RichText::new(format!(
                                                    "Driver: {} | Sensor: {} | Pole Pairs: {} | Max V: {:.1}V",
                                                    driver_str,
                                                    sensor_str,
                                                    cfg.defaults.pole_pairs,
                                                    cfg.safety.max_voltage_v
                                                ))
                                                .size(11.0)
                                                .color(text_muted),
                                            );
                                        });

                                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                            let setup_label = if experience == ExperienceMode::Beginner {
                                                "Start Setup"
                                            } else {
                                                "Open Setup"
                                            };
                                            let open_btn = egui::Button::new(
                                                RichText::new(setup_label).size(11.0).strong().color(Color32::WHITE),
                                            )
                                            .fill(theme.primary())
                                            .stroke(Stroke::new(1.0, border_subtle))
                                            .corner_radius(CornerRadius::same(6));

                                            if ui.add(open_btn).clicked() {
                                                action = HomeAction::LaunchSetup {
                                                    board_id: Some(cfg.board.name.clone()),
                                                    step: Some(0),
                                                };
                                            }

                                            if entry.path.is_some() || entry.raw_toml.is_some() {
                                                let edit_btn = egui::Button::new(
                                                    RichText::new("Edit TOML").size(11.0).color(text_main),
                                                )
                                                .fill(theme.bg_base())
                                                .stroke(Stroke::new(1.0, border_subtle))
                                                .corner_radius(CornerRadius::same(6));

                                                if ui.add(edit_btn).clicked() {
                                                    action = HomeAction::OpenBoardToml {
                                                        toml_path: if path_str.is_empty() { None } else { Some(path_str.clone()) },
                                                        raw_toml: entry.raw_toml.clone(),
                                                        board_name: cfg.board.name.clone(),
                                                    };
                                                }
                                            }
                                        });
                                    });
                                });
                            ui.add_space(6.0);
                        }
                    });
                });
        });

        // ---------------------------------------------------------------------
        // NEW PROJECT MODAL
        // ---------------------------------------------------------------------
        if self.new_project_modal_open {
            egui::Window::new(if self.new_project_is_bareboot {
                "Create New BareBOOT Target"
            } else {
                "Create New BareFOC Board Config"
            })
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
            .show(ui.ctx(), |ui| {
                ui.set_width(360.0);
                egui::Grid::new("new_project_modal_grid")
                    .num_columns(2)
                    .spacing(Vec2::new(14.0, 8.0))
                    .show(ui, |ui| {
                        ui.label(RichText::new("Project Name:").color(text_muted));
                        ui.text_edit_singleline(&mut self.new_project_name);
                        ui.end_row();

                        ui.label(RichText::new("Target MCU:").color(text_muted));
                        egui::ComboBox::from_id_salt("modal_mcu_select")
                            .selected_text(&self.new_project_chip)
                            .show_ui(ui, |ui| {
                                for chip in ["STM32H503", "STM32F405", "STM32G431", "CH32V203", "RP2350", "ESP32-S3"] {
                                    ui.selectable_value(&mut self.new_project_chip, chip.to_string(), chip);
                                }
                            });
                        ui.end_row();

                        if self.new_project_is_bareboot {
                            ui.label(RichText::new("Boot Transport:").color(text_muted));
                            egui::ComboBox::from_id_salt("modal_boot_bus_select")
                                .selected_text(&self.new_project_bus)
                                .show_ui(ui, |ui| {
                                    for bus in ["UART (250000 baud)", "CAN Bus (1 Mbps)", "I2C (0x30 / 0x40)", "USB Katapult"] {
                                        ui.selectable_value(&mut self.new_project_bus, bus.to_string(), bus);
                                    }
                                });
                            ui.end_row();
                        } else {
                            ui.label(RichText::new("Gate Driver:").color(text_muted));
                            egui::ComboBox::from_id_salt("modal_gate_drv_select")
                                .selected_text(&self.new_project_driver)
                                .show_ui(ui, |ui| {
                                    for drv in ["DRV8311H", "DRV8301", "Simple 3-PWM", "Simple 6-PWM"] {
                                        ui.selectable_value(&mut self.new_project_driver, drv.to_string(), drv);
                                    }
                                });
                            ui.end_row();

                            ui.label(RichText::new("Rotor Sensor:").color(text_muted));
                            egui::ComboBox::from_id_salt("modal_rotor_sensor_select")
                                .selected_text(&self.new_project_sensor)
                                .show_ui(ui, |ui| {
                                    for sens in ["MT6701 SSI", "AS5600 I2C", "AS5048A SPI", "Hall Sensors"] {
                                        ui.selectable_value(&mut self.new_project_sensor, sens.to_string(), sens);
                                    }
                                });
                            ui.end_row();
                        }
                    });

                ui.add_space(14.0);
                ui.horizontal(|ui| {
                    if ui.button("Cancel").clicked() {
                        self.new_project_modal_open = false;
                    }

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let create_btn = egui::Button::new(
                            RichText::new("Create Project").strong().color(Color32::WHITE),
                        )
                        .fill(if self.new_project_is_bareboot { accent_amber } else { accent_cyan })
                        .stroke(Stroke::new(1.0, border_subtle))
                        .corner_radius(CornerRadius::same(6));

                        if ui.add(create_btn).clicked() {
                            self.new_project_modal_open = false;
                            action = HomeAction::NewProject {
                                is_bareboot: self.new_project_is_bareboot,
                                name: self.new_project_name.clone(),
                                chip: self.new_project_chip.clone(),
                            };
                        }
                    });
                });
            });
        }

        action
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_home_default_state() {
        let state = HomeState::default();
        assert_eq!(state.mode, WorkspaceMode::BarefocMotor);
        assert_eq!(state.selected_baud, 250000);
        assert!(!state.new_project_modal_open);
    }

    #[test]
    fn test_workspace_mode_toggle() {
        let mut state = HomeState::default();
        assert_eq!(state.mode, WorkspaceMode::BarefocMotor);
        state.mode = WorkspaceMode::BarebootBootloader;
        assert_eq!(state.mode, WorkspaceMode::BarebootBootloader);
    }
}
