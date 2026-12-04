//! Responsive Home Hub for bareConfig Workbench.
//!
//! Dynamically populates board presets from `bareFOC/examples/*/barefoc.cfg`
//! (local or fetched live from GitHub) and auto-detected adapters/probes,
//! adapting between a 220px sidebar (>= 900px) and stacked layout (< 900px)
//! with fluid 1-3 column board preset cards.

use egui::{CornerRadius, Frame, Margin, RichText, Stroke, Ui, Vec2};
use crate::bsp::discovery::DiscoveredBoard;
use crate::engine::transports::{AdapterKind, DetectedAdapter};
use crate::icons;
use crate::theme::ThemeMode;

pub enum HomeAction {
    None,
    RefreshAdapters,
    SyncFromGithub,
    Connect { transport: usize, port: String, baud: u32 },
    OpenBarefocProject { cfg_path: String },
    OpenBarebootTarget { cfg_path: String },
    OpenBoardCfg {
        cfg_path: Option<String>,
        raw_cfg: Option<String>,
        board_name: String,
    },
    LaunchSetup { board_id: Option<String> },
    LaunchStudio,
    NewProject {
        is_bareboot: bool,
        name: String,
        chip: String,
        starter_cfg: String,
    },
}

pub struct HomeState {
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
    /// Static 7-bit BareBoot I2C address (`0x08..=0x77`) written to the `BBADDR01` slot.
    pub new_project_static_addr: u8,
}

impl Default for HomeState {
    fn default() -> Self {
        Self {
            selected_port: "/dev/ttyACM0".to_string(),
            selected_baud: 250000,
            selected_transport: 1,

            new_project_modal_open: false,
            new_project_is_bareboot: false,
            new_project_name: "my_custom_actuator".to_string(),
            new_project_chip: "stm32h503kbu6".to_string(),
            new_project_driver: "drv8311".to_string(),
            new_project_sensor: "mt6701_ssi".to_string(),
            new_project_bus: "uart".to_string(),
            new_project_static_addr: 0x20,
        }
    }
}

impl HomeState {
    /// Generates a valid starter `barefoc.cfg` or `bareboot.cfg` from the New Project modal fields.
    pub fn generate_starter_cfg(&self) -> String {
        let name = if self.new_project_name.trim().is_empty() {
            "custom_board"
        } else {
            self.new_project_name.trim()
        };
        let mcu = self.new_project_chip.to_ascii_lowercase();
        if self.new_project_is_bareboot {
            let family = if mcu.starts_with("stm32h5") {
                "stm32h5"
            } else if mcu.starts_with("stm32g4") {
                "stm32g4"
            } else if mcu.starts_with("stm32f4") {
                "stm32f4"
            } else if mcu.starts_with("rp2350") {
                "rp2350"
            } else if mcu.starts_with("ch32") {
                "ch32v2"
            } else {
                "stm32h5"
            };
            // Emit the unified `[communication host]` port schema. `protocol` drives
            // BareBoot's compile-time `host_i2c` / `host_i3c` transport selection;
            // `address` is the static 7-bit I2C address provisioned into BBADDR01.
            let addr = self.new_project_static_addr.clamp(0x08, 0x77);
            let bus = self.new_project_bus.to_ascii_lowercase();
            let comm = match bus.as_str() {
                "i2c" => format!(
                    "[communication host]\nprotocol: i2c\nperipheral: I2C2\nrole: target\nbootloader: true\nscl_pin: PB3\nsda_pin: PB4\naddress: 0x{addr:02X}\n"
                ),
                "i3c" => format!(
                    "[communication host]\nprotocol: i3c\nperipheral: I3C2\nrole: target\nbootloader: true\nscl_pin: PB3\nsda_pin: PB4\nbitrate: 1000000\naddress: 0x{addr:02X}\n"
                ),
                "can" => "[communication host]\nprotocol: can\nperipheral: FDCAN1\nrole: target\nbootloader: true\ntx_pin: PB9\nrx_pin: PB8\nbitrate: 1000000\n".to_string(),
                "usb" => "[communication host]\nprotocol: usb\nrole: target\nbootloader: true\n".to_string(),
                _ => "[communication host]\nprotocol: uart\nperipheral: USART1\nrole: target\nbootloader: true\ntx_pin: PB6\nrx_pin: PB7\nbitrate: 250000\n".to_string(),
            };
            format!(
                "[board]\nname: {name}\nfamily: {family}\nmcu: {mcu}\nsystem_clock_hz: 250000000\n\n{comm}\n[bootloader]\nboot_window_ms: 250\n"
            )
        } else {
            format!(
                r#"[board]
name: {name}
description: Custom BareFOC Board ({mcu})
mcu: {mcu}

[communication uart1]
protocol: uart
bootloader: true
tx_pin: PB6
rx_pin: PB7
bitrate: 250000

[safety]
max_voltage: 24.0
max_current: 5.0
max_velocity_rad: 200.0

[motor_driver]
type: {}
pwm_pin: PB5, PA9, PA8
en_pin: PB1, PB0, PA7
sleep_pin: PB15

[sensor motor]
type: {}
bus: SPI2
clk_pin: PA12
data_pin: PA15
cs_pin: !PA11
"#,
                self.new_project_driver, self.new_project_sensor
            )
        }
    }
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
                        self.new_project_modal_open = true;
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
                RichText::new("Discovered from bareFOC/examples/*/barefoc.cfg.")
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
                            .motor_driver
                            .values()
                            .next()
                            .map(|g| g.driver_type.as_str())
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

                                        if entry.path.is_some() || entry.raw_cfg.is_some() {
                                            let edit_btn = egui::Button::new(
                                                RichText::new("Edit Config").size(12.5).color(text_main),
                                            )
                                            .fill(theme.base_100())
                                            .stroke(Stroke::new(1.0, border_subtle))
                                            .corner_radius(CornerRadius::same(6));
                                            if ui.add_sized([96.0, 34.0], edit_btn).clicked() {
                                                action = Some(HomeAction::OpenBoardCfg {
                                                    cfg_path: if path_str.is_empty() { None } else { Some(path_str.clone()) },
                                                    raw_cfg: entry.raw_cfg.clone(),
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

        egui::Window::new("Create New Project")
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
        .show(ui.ctx(), |ui| {
            ui.set_width(360.0);
            ui.horizontal(|ui| {
                ui.label(RichText::new("Project Type:").color(text_muted));
                ui.radio_value(&mut self.new_project_is_bareboot, false, "BareFOC (barefoc.cfg)");
                ui.radio_value(&mut self.new_project_is_bareboot, true, "BareBOOT (bareboot.cfg)");
            });
            ui.add_space(8.0);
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
                            for chip in ["stm32h503kbu6", "stm32f405rg", "stm32g431cb", "ch32v203c8t6", "rp2350"] {
                                ui.selectable_value(&mut self.new_project_chip, chip.to_string(), chip);
                            }
                        });
                    ui.end_row();

                    if self.new_project_is_bareboot {
                        ui.label(RichText::new("Boot Transport:").color(text_muted));
                        egui::ComboBox::from_id_salt("modal_boot_bus_select")
                            .selected_text(&self.new_project_bus)
                            .show_ui(ui, |ui| {
                                for bus in ["uart", "i2c", "i3c", "can", "usb"] {
                                    ui.selectable_value(&mut self.new_project_bus, bus.to_string(), bus);
                                }
                            });
                        ui.end_row();

                        if matches!(self.new_project_bus.as_str(), "i2c" | "i3c") {
                            ui.label(RichText::new("Static Address:").color(text_muted));
                            ui.horizontal(|ui| {
                                let mut addr = self.new_project_static_addr as i32;
                                if ui.add(egui::DragValue::new(&mut addr).range(0x08..=0x77).hexadecimal(2, false, true)).changed() {
                                    self.new_project_static_addr = addr as u8;
                                }
                                ui.label(RichText::new("7-bit, BBADDR01 slot").size(11.0).color(text_muted));
                            });
                            ui.end_row();
                        }
                    } else {
                        ui.label(RichText::new("Gate Driver:").color(text_muted));
                        egui::ComboBox::from_id_salt("modal_gate_drv_select")
                            .selected_text(&self.new_project_driver)
                            .show_ui(ui, |ui| {
                                for drv in ["drv8311", "drv8301", "3pwm", "6pwm"] {
                                    ui.selectable_value(&mut self.new_project_driver, drv.to_string(), drv);
                                }
                            });
                        ui.end_row();

                        ui.label(RichText::new("Rotor Sensor:").color(text_muted));
                        egui::ComboBox::from_id_salt("modal_rotor_sensor_select")
                            .selected_text(&self.new_project_sensor)
                            .show_ui(ui, |ui| {
                                for sens in ["mt6701_ssi", "as5600_i2c", "as5048a_spi", "hall", "sensorless_bemf", "sensorless_ortega", "sensorless_hfi"] {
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
                            starter_cfg: self.generate_starter_cfg(),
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
        assert_eq!(state.selected_baud, 250000);
        assert!(!state.new_project_modal_open);
        assert!(!state.new_project_is_bareboot);
    }

    #[test]
    fn test_new_project_starter_cfg_generation() {
        let mut state = HomeState::default();
        let foc_cfg = state.generate_starter_cfg();
        assert!(crate::bsp::schema::parse_barefoc_cfg(&foc_cfg).is_ok());

        state.new_project_is_bareboot = true;
        let boot_cfg = state.generate_starter_cfg();
        assert!(crate::bsp::schema::parse_bareboot_cfg(&boot_cfg).is_ok());
    }

    #[test]
    fn test_bareboot_i2c_static_address_starter_cfg() {
        let mut state = HomeState::default();
        state.new_project_is_bareboot = true;
        state.new_project_bus = "i2c".to_string();
        state.new_project_static_addr = 0x21;
        let cfg = state.generate_starter_cfg();
        assert!(cfg.contains("protocol: i2c"));
        assert!(cfg.contains("peripheral: I2C2"));
        assert!(cfg.contains("address: 0x21"));
        assert!(crate::bsp::schema::parse_bareboot_cfg(&cfg).is_ok());
    }

    #[test]
    fn test_bareboot_i3c_starter_cfg() {
        let mut state = HomeState::default();
        state.new_project_is_bareboot = true;
        state.new_project_bus = "i3c".to_string();
        state.new_project_static_addr = 0x40;
        let cfg = state.generate_starter_cfg();
        assert!(cfg.contains("protocol: i3c"));
        assert!(cfg.contains("peripheral: I3C2"));
        assert!(crate::bsp::schema::parse_bareboot_cfg(&cfg).is_ok());
    }
}
