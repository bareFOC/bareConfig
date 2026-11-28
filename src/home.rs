//! Responsive Home Hub for bareConfig Workbench.
//!
//! Dynamically populates board presets from `bareFOC/examples/*/barefoc.toml`
//! (local or fetched live from GitHub) and auto-detected adapters/probes,
//! adapting between a 220px sidebar (>= 900px) and stacked layout (< 900px)
//! with fluid 1-3 column board preset cards.

use egui::{CornerRadius, Frame, Margin, RichText, Stroke, Ui, Vec2};
use crate::bsp::discovery::DiscoveredBoard;
use crate::engine::transports::{AdapterKind, DetectedAdapter};
use crate::icons;
use crate::theme::ThemeMode;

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
    LaunchSetup { board_id: Option<String> },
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
    /// Renders the responsive Home Hub.
    pub fn render(
        &mut self,
        ui: &mut Ui,
        theme: &ThemeMode,
        discovered_boards: &[DiscoveredBoard],
        detected_adapters: &[DetectedAdapter],
        github_syncing: bool,
    ) -> HomeAction {
        let mut action = HomeAction::None;
        let is_compact = ui.available_width() < 900.0;

        if is_compact {
            egui::ScrollArea::vertical()
                .auto_shrink([false, false])
                .show(ui, |ui| {
                    ui.vertical(|ui| {
                        if let Some(a) = self.render_connection_panel(ui, theme, detected_adapters, true) {
                            action = a;
                        }
                        ui.add_space(10.0);
                        if let Some(a) = self.render_boards_grid(ui, theme, discovered_boards, github_syncing) {
                            action = a;
                        }
                    });
                });
        } else {
            let full_h = ui.available_height();
            let sidebar_inner_h = (full_h - 26.0).max(200.0);
            ui.horizontal(|ui| {
                Frame::new()
                    .fill(theme.base_200())
                    .stroke(Stroke::new(1.0, theme.base_300()))
                    .corner_radius(CornerRadius::same(8))
                    .inner_margin(Margin::same(12))
                    .show(ui, |ui| {
                        ui.set_width(220.0);
                        ui.set_min_height(sidebar_inner_h);
                        if let Some(a) = self.render_connection_panel(ui, theme, detected_adapters, false) {
                            action = a;
                        }
                    });

                ui.add_space(10.0);

                egui::ScrollArea::vertical()
                    .auto_shrink([false, false])
                    .max_height(full_h)
                    .show(ui, |ui| {
                        ui.set_min_height(full_h);
                        if let Some(a) = self.render_boards_grid(ui, theme, discovered_boards, github_syncing) {
                            action = a;
                        }
                    });
            });
        }

        if let Some(a) = self.render_new_project_modal(ui, theme) {
            action = a;
        }

        action
    }

    fn render_connection_panel(
        &mut self,
        ui: &mut Ui,
        theme: &ThemeMode,
        detected_adapters: &[DetectedAdapter],
        compact: bool,
    ) -> Option<HomeAction> {
        let mut action = None;
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();
        let accent_cyan = theme.accent_barefoc();
        let accent_amber = theme.accent_bareboot();
        let border_subtle = theme.base_300();

        let mut inner = |ui: &mut Ui, action: &mut Option<HomeAction>| {
            ui.vertical(|ui| {
                ui.horizontal(|ui| {
                    icons::render_icon(ui, "link", 16.0, accent_cyan);
                    ui.add_space(4.0);
                    ui.label(RichText::new("Hardware Connection").size(14.0).strong().color(text_main));
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.add_sized([68.0, 28.0], egui::Button::new(RichText::new("Refresh").size(11.5))).clicked() {
                            *action = Some(HomeAction::RefreshAdapters);
                        }
                    });
                });

                ui.add_space(6.0);
                if detected_adapters.is_empty() {
                    ui.label(
                        RichText::new("No USB/SWD adapters detected (Simulation ready).")
                            .size(11.5)
                            .color(text_muted),
                    );
                } else {
                    ui.horizontal_wrapped(|ui| {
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
                    });
                }

                ui.add_space(6.0);
                let field_w = if compact { 200.0 } else { 196.0 };

                ui.horizontal_wrapped(|ui| {
                    egui::ComboBox::from_id_salt("home_quick_transport_cb")
                        .selected_text(match self.selected_transport {
                            0 => "Simulation (Offline Demo)",
                            1 => "USB Serial (UART)",
                            2 => "I2C Bus",
                            3 => "I3C Bus",
                            4 => "CAN Bus",
                            5 => "SWD Probe (probe-rs)",
                            _ => "Unknown",
                        })
                        .width(field_w)
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut self.selected_transport, 0, "Simulation (Offline Demo)");
                            ui.selectable_value(&mut self.selected_transport, 1, "USB Serial (UART)");
                            ui.selectable_value(&mut self.selected_transport, 2, "I2C Bus");
                            ui.selectable_value(&mut self.selected_transport, 3, "I3C Bus");
                            ui.selectable_value(&mut self.selected_transport, 4, "CAN Bus");
                            ui.selectable_value(&mut self.selected_transport, 5, "SWD Probe (probe-rs)");
                        });

                    if self.selected_transport != 0 {
                        ui.add(egui::TextEdit::singleline(&mut self.selected_port).desired_width(field_w));
                    }

                    if self.selected_transport == 1 {
                        egui::ComboBox::from_id_salt("home_quick_baud_cb")
                            .selected_text(format!("{} baud", self.selected_baud))
                            .width(field_w)
                            .show_ui(ui, |ui| {
                                for b in [115200, 250000, 500000, 921600, 1000000, 2000000] {
                                    ui.selectable_value(&mut self.selected_baud, b, format!("{b} baud"));
                                }
                            });
                    }
                });

                ui.add_space(8.0);
                ui.horizontal_wrapped(|ui| {
                    let connect_btn = egui::Button::new(
                        RichText::new("Connect").size(13.0).strong().color(theme.primary_content()),
                    )
                    .fill(theme.primary())
                    .stroke(Stroke::new(1.0, theme.primary()))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([120.0, 36.0], connect_btn).clicked() {
                        *action = Some(HomeAction::Connect {
                            transport: self.selected_transport,
                            port: self.selected_port.clone(),
                            baud: self.selected_baud,
                        });
                    }

                    let new_foc_btn = egui::Button::new(
                        RichText::new("New Board").size(12.5).color(text_main),
                    )
                    .fill(theme.base_100())
                    .stroke(Stroke::new(1.0, border_subtle))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([96.0, 36.0], new_foc_btn).clicked() {
                        self.new_project_is_bareboot = false;
                        self.new_project_modal_open = true;
                    }
                });

                ui.add_space(10.0);
                ui.separator();
                ui.add_space(8.0);
                ui.label(RichText::new("Workspace Mode").size(12.0).strong().color(text_muted));
                ui.add_space(4.0);

                let foc_active = self.mode == WorkspaceMode::BarefocMotor;
                let boot_active = self.mode == WorkspaceMode::BarebootBootloader;

                ui.horizontal_wrapped(|ui| {
                    let foc_btn = egui::Button::new(
                        RichText::new("BareFOC")
                            .size(12.5)
                            .strong()
                            .color(if foc_active { theme.secondary_content() } else { text_main }),
                    )
                    .fill(if foc_active { accent_cyan } else { theme.base_100() })
                    .stroke(Stroke::new(1.0, border_subtle))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([92.0, 34.0], foc_btn).clicked() {
                        self.mode = WorkspaceMode::BarefocMotor;
                    }

                    let boot_btn = egui::Button::new(
                        RichText::new("BareBOOT")
                            .size(12.5)
                            .strong()
                            .color(if boot_active { theme.accent_content() } else { text_main }),
                    )
                    .fill(if boot_active { accent_amber } else { theme.base_100() })
                    .stroke(Stroke::new(1.0, border_subtle))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([96.0, 34.0], boot_btn).clicked() {
                        self.mode = WorkspaceMode::BarebootBootloader;
                    }
                });
            });
        };

        if compact {
            Frame::new()
                .fill(theme.base_200())
                .stroke(Stroke::new(1.0, border_subtle))
                .corner_radius(CornerRadius::same(8))
                .inner_margin(Margin::same(12))
                .show(ui, |ui| {
                    inner(ui, &mut action);
                });
        } else {
            inner(ui, &mut action);
        }

        action
    }

    fn render_boards_grid(
        &mut self,
        ui: &mut Ui,
        theme: &ThemeMode,
        discovered_boards: &[DiscoveredBoard],
        github_syncing: bool,
    ) -> Option<HomeAction> {
        let mut action = None;
        let bg_card = theme.base_200();
        let border_subtle = theme.base_300();
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();
        let accent_cyan = theme.accent_barefoc();

        ui.vertical(|ui| {
            ui.horizontal_wrapped(|ui| {
                icons::render_icon(ui, "cpu", 20.0, accent_cyan);
                ui.add_space(4.0);
                ui.heading(
                    RichText::new("BareFOC Boards & Examples")
                        .size(19.0)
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
                        RichText::new(sync_label).size(12.5).color(text_main),
                    )
                    .fill(bg_card)
                    .stroke(Stroke::new(1.0, border_subtle))
                    .corner_radius(CornerRadius::same(6))
                    .min_size(Vec2::new(128.0, 34.0));
                    if ui.add_enabled(!github_syncing, sync_btn).clicked() {
                        action = Some(HomeAction::SyncFromGithub);
                    }
                });
            });

            ui.label(
                RichText::new("Discovered from bareFOC/examples/*/barefoc.toml.")
                    .size(12.5)
                    .color(text_muted),
            );
            ui.add_space(10.0);

            if discovered_boards.is_empty() {
                ui.label(RichText::new("No boards discovered yet.").size(13.0).color(text_muted));
                return;
            }

            let avail_w = ui.available_width().max(260.0);
            let spacing = 10.0;
            let cols = ((avail_w / 320.0).floor() as usize).clamp(1, 3);
            let card_w = ((avail_w - spacing * (cols.saturating_sub(1) as f32)) / cols as f32).max(220.0);

            for row in discovered_boards.chunks(cols) {
                ui.horizontal(|ui| {
                    for entry in row {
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
                                ui.set_width((card_w - 26.0).max(180.0));
                                ui.vertical(|ui| {
                                    ui.horizontal_wrapped(|ui| {
                                        icons::render_icon(ui, "cpu", 18.0, accent_cyan);
                                        ui.label(RichText::new(&cfg.board.name).size(14.5).strong().color(text_main));
                                        ui.label(
                                            RichText::new(&cfg.board.mcu)
                                                .size(12.0)
                                                .strong()
                                                .color(accent_cyan),
                                        );
                                    });
                                    ui.add_space(4.0);
                                    ui.label(RichText::new(&cfg.board.description).size(12.0).color(text_muted));
                                    ui.add_space(4.0);
                                    ui.label(
                                        RichText::new(format!(
                                            "Driver: {driver_str} | Sensor: {sensor_str} | PP: {} | Max: {:.1}V",
                                            cfg.defaults.pole_pairs,
                                            cfg.safety.max_voltage_v
                                        ))
                                        .size(11.5)
                                        .color(text_muted),
                                    );
                                    ui.add_space(8.0);
                                    ui.horizontal_wrapped(|ui| {
                                        let open_btn = egui::Button::new(
                                            RichText::new("Open Setup").size(12.5).strong().color(theme.primary_content()),
                                        )
                                        .fill(theme.primary())
                                        .stroke(Stroke::new(1.0, theme.primary()))
                                        .corner_radius(CornerRadius::same(6));
                                        if ui.add_sized([104.0, 34.0], open_btn).clicked() {
                                            action = Some(HomeAction::LaunchSetup {
                                                board_id: Some(cfg.board.name.clone()),
                                            });
                                        }

                                        if entry.path.is_some() || entry.raw_toml.is_some() {
                                            let edit_btn = egui::Button::new(
                                                RichText::new("Edit TOML").size(12.5).color(text_main),
                                            )
                                            .fill(theme.base_100())
                                            .stroke(Stroke::new(1.0, border_subtle))
                                            .corner_radius(CornerRadius::same(6));
                                            if ui.add_sized([92.0, 34.0], edit_btn).clicked() {
                                                action = Some(HomeAction::OpenBoardToml {
                                                    toml_path: if path_str.is_empty() { None } else { Some(path_str.clone()) },
                                                    raw_toml: entry.raw_toml.clone(),
                                                    board_name: cfg.board.name.clone(),
                                                });
                                            }
                                        }
                                    });
                                });
                            });
                    }
                });
                ui.add_space(8.0);
            }
        });

        action
    }

    fn render_new_project_modal(&mut self, ui: &mut Ui, theme: &ThemeMode) -> Option<HomeAction> {
        if !self.new_project_modal_open {
            return None;
        }
        let mut action = None;
        let text_muted = theme.text_muted();
        let border_subtle = theme.base_300();

        egui::Window::new(if self.new_project_is_bareboot {
            "Create New BareBOOT Target"
        } else {
            "Create New BareFOC Board Config"
        })
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
        .show(ui.ctx(), |ui| {
            ui.set_width(340.0);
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
                if ui.add_sized([84.0, 34.0], egui::Button::new("Cancel")).clicked() {
                    self.new_project_modal_open = false;
                }

                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let create_btn = egui::Button::new(
                        RichText::new("Create Project").strong().color(theme.primary_content()),
                    )
                    .fill(theme.primary())
                    .stroke(Stroke::new(1.0, border_subtle))
                    .corner_radius(CornerRadius::same(6));

                    if ui.add_sized([124.0, 34.0], create_btn).clicked() {
                        self.new_project_modal_open = false;
                        action = Some(HomeAction::NewProject {
                            is_bareboot: self.new_project_is_bareboot,
                            name: self.new_project_name.clone(),
                            chip: self.new_project_chip.clone(),
                        });
                    }
                });
            });
        });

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
