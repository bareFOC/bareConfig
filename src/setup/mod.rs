//! Unified 3-Tab Setup View with `.cfg`-Driven ProjectKind Auto-Detection.
//!
//! Automatically detects `ProjectKind::Barefoc` vs `ProjectKind::Bareboot` from
//! the active Klipper-style `.cfg` and keeps all 3 tabs synchronized via a shared Active Target Header:
//! 1. `OverviewBus`: Live pinout/validation + host bus settings + Apply & Connect
//! 2. `Flash`: Unified BareFOC app & BareBoot/Katapult bootloader deployment
//! 3. `CfgConfig`: On-disk / browser Config editor

pub mod app_flasher;
pub mod board_pins;
pub mod bootloader_flasher;
pub mod cfg_editor;
pub mod host_comm;

use egui::{CornerRadius, Frame, Margin, RichText, Stroke, Ui};
use crate::bsp::discovery::DiscoveredBoard;
use crate::bsp::schema::{
    parse_bareboot_cfg, parse_barefoc_cfg, BarebootCfgConfig, BarefocBoardConfig,
};
use crate::engine::worker::{TransportConfig, WorkerCommand, WorkerHandles};
use crate::icons;
use crate::theme::ThemeMode;

pub use app_flasher::AppFlasherState;
pub use bootloader_flasher::BootloaderFlasherState;
pub use cfg_editor::CfgEditorState;
pub use host_comm::HostCommSettings;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ProjectKind {
    #[default]
    Barefoc,
    Bareboot,
}

/// Auto-detect whether a configuration is BareFOC (`barefoc.cfg`) or BareBOOT (`bareboot.cfg`).
pub fn detect_project_kind(file_path: &str, content: &str) -> ProjectKind {
    if file_path.trim().ends_with("bareboot.cfg") {
        return ProjectKind::Bareboot;
    }
    if parse_barefoc_cfg(content).is_ok() {
        return ProjectKind::Barefoc;
    }
    if parse_bareboot_cfg(content).is_ok()
        || ((content.contains("[bareboot]") || content.contains("boot_window_ms"))
            && !content.contains("[motor_driver]")
            && !content.contains("[sensor"))
    {
        return ProjectKind::Bareboot;
    }
    ProjectKind::Barefoc
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SetupPage {
    #[default]
    OverviewBus,
    Flash,
    CfgConfig,
}

#[derive(Debug, Clone, Default)]
pub struct SetupState {
    pub active_page: SetupPage,
    pub project_kind: ProjectKind,
    pub host_comm: HostCommSettings,
    pub bootloader_flasher: BootloaderFlasherState,
    pub app_flasher: AppFlasherState,
    pub cfg_editor: CfgEditorState,
    pub selected_bsp_name: String,
    pub parsed_barefoc: Option<BarefocBoardConfig>,
    pub parsed_bareboot: Option<BarebootCfgConfig>,
    pub unified_flash_transport: usize, // 0 = probe-rs SWD, 1 = UART, 2 = I2C/I3C, 3 = CAN
    pub unified_preserve_nvm: bool,
}

impl SetupState {
    pub fn new_synced() -> Self {
        let mut s = Self {
            unified_preserve_nvm: true,
            ..Self::default()
        };
        s.sync_from_cfg();
        s
    }

    /// Re-evaluates `ProjectKind` and synchronizes `host_comm`, `app_flasher`, and
    /// `bootloader_flasher` from the active `cfg_editor` buffer.
    pub fn sync_from_cfg(&mut self) {
        self.project_kind = detect_project_kind(&self.cfg_editor.file_path, &self.cfg_editor.content);
        self.cfg_editor.is_bareboot = self.project_kind == ProjectKind::Bareboot;

        match self.project_kind {
            ProjectKind::Barefoc => {
                if let Ok(cfg) = parse_barefoc_cfg(&self.cfg_editor.content) {
                    self.selected_bsp_name = cfg.board.name.clone();
                    self.app_flasher.selected_board_name = cfg.board.name.clone();
                    self.app_flasher.chip_name = cfg.board.mcu.clone();
                    self.bootloader_flasher.target_chip = cfg.board.mcu.clone();

                    if let Some((_, comm)) = cfg
                        .communication
                        .iter()
                        .find(|(_, c)| c.bootloader)
                        .or_else(|| cfg.communication.iter().next())
                    {
                        let proto = comm.protocol.to_ascii_lowercase();
                        match proto.as_str() {
                            "i2c" | "i3c" => {
                                self.host_comm.active_bus = 1;
                                self.host_comm.host_protocol = proto.clone();
                                if let Some(peripheral) = &comm.peripheral {
                                    self.host_comm.host_peripheral = peripheral.clone();
                                }
                                if let Some(addr) = comm.address {
                                    self.host_comm.i2c_address = addr;
                                    self.bootloader_flasher.static_addr = addr;
                                }
                                if let Some(pin) = &comm.scl_pin {
                                    self.host_comm.i2c_scl_pin = pin.to_klipper_string();
                                }
                                if let Some(pin) = &comm.sda_pin {
                                    self.host_comm.i2c_sda_pin = pin.to_klipper_string();
                                }
                                self.unified_flash_transport = 2;
                            }
                            "can" => {
                                self.host_comm.active_bus = 2;
                                if let Some(br) = comm.bitrate {
                                    self.host_comm.can_bitrate = br;
                                }
                                self.host_comm.can_node_id = cfg.defaults.node_id;
                                if let Some(pin) = &comm.tx_pin {
                                    self.host_comm.can_tx_pin = pin.to_klipper_string();
                                }
                                if let Some(pin) = &comm.rx_pin {
                                    self.host_comm.can_rx_pin = pin.to_klipper_string();
                                }
                                self.unified_flash_transport = 3;
                            }
                            "usb" => {
                                self.host_comm.active_bus = 3;
                                self.unified_flash_transport = 0;
                            }
                            _ => {
                                self.host_comm.active_bus = 0;
                                if let Some(br) = comm.bitrate {
                                    self.host_comm.uart_baud = br;
                                }
                                if let Some(pin) = &comm.tx_pin {
                                    self.host_comm.uart_tx_pin = pin.to_klipper_string();
                                }
                                if let Some(pin) = &comm.rx_pin {
                                    self.host_comm.uart_rx_pin = pin.to_klipper_string();
                                }
                                self.unified_flash_transport = 1;
                            }
                        }
                        self.bootloader_flasher.bootloader_bin = cfg
                            .assets
                            .bootloader_bin
                            .clone()
                            .unwrap_or_else(|| format!("katapult_{proto}.bin"));
                    }
                    self.parsed_barefoc = Some(cfg);
                    self.parsed_bareboot = None;
                }
            }
            ProjectKind::Bareboot => {
                if let Ok(cfg) = parse_bareboot_cfg(&self.cfg_editor.content) {
                    self.selected_bsp_name = cfg.board.mcu.clone();
                    self.bootloader_flasher.target_chip = cfg.board.mcu.clone();
                    self.app_flasher.chip_name = cfg.board.mcu.clone();
                    if let Some(comm) = cfg.communication.values().find(|c| c.bootloader).or_else(|| cfg.communication.values().next()) {
                        match comm.protocol.to_ascii_lowercase().as_str() {
                            "i2c" | "i3c" => {
                                self.host_comm.active_bus = 1;
                                self.host_comm.host_protocol = comm.protocol.to_ascii_lowercase();
                                if let Some(peripheral) = &comm.peripheral {
                                    self.host_comm.host_peripheral = peripheral.clone();
                                }
                                if let Some(addr) = comm.address {
                                    self.host_comm.i2c_address = addr;
                                    self.bootloader_flasher.static_addr = addr;
                                }
                                if let Some(pin) = &comm.scl_pin {
                                    self.host_comm.i2c_scl_pin = pin.to_klipper_string();
                                }
                                if let Some(pin) = &comm.sda_pin {
                                    self.host_comm.i2c_sda_pin = pin.to_klipper_string();
                                }
                                self.unified_flash_transport = 2;
                            }
                            "can" => {
                                self.host_comm.active_bus = 2;
                                self.unified_flash_transport = 3;
                            }
                            "usb" => {
                                self.host_comm.active_bus = 3;
                                self.unified_flash_transport = 0;
                            }
                            _ => {
                                self.host_comm.active_bus = 0;
                                self.unified_flash_transport = 1;
                            }
                        }
                    }
                    self.parsed_bareboot = Some(cfg);
                    self.parsed_barefoc = None;
                }
            }
        }
    }

    pub fn render(
        &mut self,
        ui: &mut Ui,
        available_boards: &[BarefocBoardConfig],
        discovered_boards: &[DiscoveredBoard],
        worker: &WorkerHandles,
        theme: &ThemeMode,
    ) {
        let bg_card = theme.base_200();
        let border_color = theme.base_300();
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();

        let is_bareboot = self.project_kind == ProjectKind::Bareboot;
        let mode_label = if is_bareboot { "BareBOOT Setup" } else { "BareFOC Setup" };
        let mode_color = if is_bareboot {
            theme.accent_bareboot()
        } else {
            theme.accent_barefoc()
        };
        let mode_icon = if is_bareboot { "bolt" } else { "cpu" };

        // Shared Active Target Header
        Frame::new()
            .fill(bg_card)
            .stroke(Stroke::new(1.0, border_color))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::symmetric(12, 8))
            .show(ui, |ui| {
                ui.horizontal_wrapped(|ui| {
                    icons::render_icon(ui, mode_icon, 18.0, mode_color);
                    ui.label(RichText::new(mode_label).size(14.0).strong().color(mode_color));
                    ui.separator();

                    ui.label(RichText::new("Target:").size(12.5).color(text_muted));
                    egui::ComboBox::from_id_salt("setup_active_target_cb")
                        .selected_text(if self.selected_bsp_name.is_empty() {
                            "Custom Config".to_string()
                        } else {
                            self.selected_bsp_name.clone()
                        })
                        .width(200.0)
                        .show_ui(ui, |ui| {
                            for entry in discovered_boards {
                                let name = &entry.config.board.name;
                                if ui.selectable_label(self.selected_bsp_name == *name, format!("{name} ({})", entry.config.board.mcu)).clicked() {
                                    if let Some(path) = &entry.path {
                                        let _ = self.cfg_editor.load_file(&path.to_string_lossy());
                                    } else if let Some(raw) = &entry.raw_cfg {
                                        self.cfg_editor.load_raw(
                                            &format!("bareFOC/examples/{name}/barefoc.cfg"),
                                            raw.clone(),
                                        );
                                    }
                                    self.sync_from_cfg();
                                }
                            }
                        });

                    if let Some(cfg) = &self.parsed_barefoc {
                        ui.separator();
                        ui.label(
                            RichText::new(format!(
                                "MCU: {} | Flash {}KB | App 0x{:08X}",
                                cfg.board.mcu,
                                cfg.memory.flash_size / 1024,
                                cfg.memory.app_origin
                            ))
                            .size(12.0)
                            .color(text_muted),
                        );
                    } else if let Some(cfg) = &self.parsed_bareboot {
                        ui.separator();
                        ui.label(
                            RichText::new(format!(
                                "MCU: {} ({}) | Clock {} MHz",
                                cfg.board.mcu,
                                cfg.board.family,
                                cfg.board.system_clock_hz / 1_000_000
                            ))
                            .size(12.0)
                            .color(text_muted),
                        );
                    }
                });
            });

        ui.add_space(8.0);

        let nav_items: &[(SetupPage, &str, &str)] = &[
            (SetupPage::OverviewBus, "Overview & Bus", "cpu"),
            (SetupPage::Flash, "Flash", "bolt"),
            (SetupPage::CfgConfig, "Config Editor", "document-text"),
        ];

        let is_compact = ui.available_width() < 900.0;

        if is_compact {
            ui.vertical(|ui| {
                Frame::new()
                    .fill(bg_card)
                    .stroke(Stroke::new(1.0, border_color))
                    .corner_radius(CornerRadius::same(8))
                    .inner_margin(Margin::symmetric(8, 8))
                    .show(ui, |ui| {
                        ui.horizontal_wrapped(|ui| {
                            for (page, title, icon_name) in nav_items {
                                let is_active = self.active_page == *page;
                                let btn_fill = if is_active { theme.primary() } else { theme.base_100() };
                                let btn_text_color = if is_active { theme.primary_content() } else { text_main };
                                let icon_tint = if is_active { theme.primary_content() } else { text_muted };

                                let btn = egui::Button::new(
                                    RichText::new(*title).size(12.5).strong().color(btn_text_color),
                                )
                                .fill(btn_fill)
                                .stroke(Stroke::new(1.0, border_color))
                                .corner_radius(CornerRadius::same(6));

                                ui.horizontal(|ui| {
                                    icons::render_icon(ui, icon_name, 16.0, icon_tint);
                                    if ui.add_sized([126.0, 34.0], btn).clicked() {
                                        self.active_page = *page;
                                    }
                                });
                            }
                        });
                    });

                ui.add_space(8.0);
                self.render_active_page(ui, available_boards, discovered_boards, worker, theme);
            });
        } else {
            let full_h = ui.available_height();
            let sidebar_inner_h = (full_h - 26.0).max(200.0);
            ui.horizontal(|ui| {
                Frame::new()
                    .fill(bg_card)
                    .stroke(Stroke::new(1.0, border_color))
                    .corner_radius(CornerRadius::same(8))
                    .inner_margin(Margin::symmetric(8, 12))
                    .show(ui, |ui| {
                        ui.set_width(200.0);
                        ui.set_min_height(sidebar_inner_h);
                        ui.vertical(|ui| {
                            for (page, title, icon_name) in nav_items {
                                let is_active = self.active_page == *page;
                                let btn_fill = if is_active { theme.primary() } else { theme.base_200() };
                                let btn_text_color = if is_active { theme.primary_content() } else { text_main };
                                let icon_tint = if is_active { theme.primary_content() } else { text_muted };

                                let btn = egui::Button::new(
                                    RichText::new(format!("  {title}"))
                                        .size(13.0)
                                        .strong()
                                        .color(btn_text_color),
                                )
                                .fill(btn_fill)
                                .stroke(Stroke::new(1.0, if is_active { theme.primary() } else { border_color }))
                                .corner_radius(CornerRadius::same(6));

                                ui.horizontal(|ui| {
                                    icons::render_icon(ui, icon_name, 16.0, icon_tint);
                                    if ui.add_sized([164.0, 34.0], btn).clicked() {
                                        self.active_page = *page;
                                    }
                                });
                                ui.add_space(4.0);
                            }
                        });
                    });

                ui.add_space(10.0);
                self.render_active_page(ui, available_boards, discovered_boards, worker, theme);
            });
        }
    }

    fn render_active_page(
        &mut self,
        ui: &mut Ui,
        available_boards: &[BarefocBoardConfig],
        discovered_boards: &[DiscoveredBoard],
        worker: &WorkerHandles,
        theme: &ThemeMode,
    ) {
        let avail_w = ui.available_width();
        let avail_h = ui.available_height();
        Frame::new()
            .fill(theme.base_100())
            .inner_margin(Margin::same(4))
            .show(ui, |ui| {
                ui.set_min_width((avail_w - 8.0).max(200.0));
                ui.set_min_height((avail_h - 8.0).max(200.0));

                match self.active_page {
                    SetupPage::OverviewBus => {
                        self.render_overview_and_bus(ui, available_boards, worker, theme);
                    }
                    SetupPage::Flash => {
                        self.render_unified_flash(ui, discovered_boards, worker, theme);
                    }
                    SetupPage::CfgConfig => {
                        let prev_content = self.cfg_editor.content.clone();
                        let prev_path = self.cfg_editor.file_path.clone();
                        cfg_editor::render_cfg_editor(
                            &mut self.cfg_editor,
                            ui,
                            theme,
                            discovered_boards,
                        );
                        if self.cfg_editor.content != prev_content || self.cfg_editor.file_path != prev_path {
                            self.sync_from_cfg();
                        }
                        if self.cfg_editor.runtime_saved {
                            self.cfg_editor.runtime_saved = false;
                            let path = self.cfg_editor.file_path.clone();
                            self.app_flasher.logs.push(format!("[ini-sync] Applying edited runtime INI {path} to board"));
                            worker.send(WorkerCommand::RestoreRuntimeProfileIni {
                                node_id: 1,
                                ini_path: path,
                                save_to_flash: true,
                            });
                        }
                    }
                }
            });
    }

    fn render_overview_and_bus(
        &mut self,
        ui: &mut Ui,
        available_boards: &[BarefocBoardConfig],
        worker: &WorkerHandles,
        theme: &ThemeMode,
    ) {
        let scroll_h = (ui.available_height() - 8.0).max(200.0);
        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .max_height(scroll_h)
            .show(ui, |ui| {
                if self.project_kind == ProjectKind::Bareboot {
                    Frame::new()
                        .fill(theme.base_200())
                        .stroke(Stroke::new(1.0, theme.base_300()))
                        .corner_radius(CornerRadius::same(8))
                        .inner_margin(Margin::same(14))
                        .show(ui, |ui| {
                            ui.heading(RichText::new("BareBOOT Bootloader Target Overview").size(16.0).strong());
                            ui.add_space(4.0);
                            if let Some(cfg) = &self.parsed_bareboot {
                                ui.label(format!("MCU: {} ({}) | Clock: {} MHz", cfg.board.mcu, cfg.board.family, cfg.board.system_clock_hz / 1_000_000));
                                ui.label(format!("Validation: {}", self.cfg_editor.validation_status));
                            } else {
                                ui.label(RichText::new(&self.cfg_editor.validation_status).color(theme.warning()));
                            }
                        });
                } else {
                    let selected_board = self.parsed_barefoc.as_ref().or_else(|| {
                        available_boards.iter().find(|b| {
                            b.board.name == self.selected_bsp_name || b.board.name.contains(&self.selected_bsp_name)
                        })
                    });
                    board_pins::render_board_pins(ui, selected_board, theme);
                }

                ui.add_space(12.0);
                host_comm::render_host_comm(ui, &mut self.host_comm, theme);
                ui.add_space(10.0);

                let apply_btn = egui::Button::new(
                    RichText::new("Apply & Connect").size(13.0).strong().color(theme.primary_content()),
                )
                .fill(theme.primary())
                .stroke(Stroke::new(1.0, theme.primary()))
                .corner_radius(CornerRadius::same(6));
                if ui.add_sized([160.0, 36.0], apply_btn).clicked() {
                    let cfg = match self.host_comm.active_bus {
                        1 => TransportConfig::I2c {
                            bus: "/dev/i2c-1".to_string(),
                            address: self.host_comm.i2c_address,
                        },
                        2 => TransportConfig::Can {
                            interface: "can0".to_string(),
                            bitrate: self.host_comm.can_bitrate,
                        },
                        3 => TransportConfig::ProbeRs {
                            chip: self.app_flasher.chip_name.clone(),
                            probe_selector: None,
                        },
                        _ => TransportConfig::Serial {
                            port: "/dev/ttyACM0".to_string(),
                            baud: self.host_comm.uart_baud,
                        },
                    };
                    worker.send(WorkerCommand::Connect(cfg));
                }
            });
    }

    fn render_unified_flash(
        &mut self,
        ui: &mut Ui,
        discovered_boards: &[DiscoveredBoard],
        worker: &WorkerHandles,
        theme: &ThemeMode,
    ) {
        let bg_card = theme.base_200();
        let border_color = theme.base_300();
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();
        let is_bareboot = self.project_kind == ProjectKind::Bareboot;

        ui.vertical(|ui| {
            Frame::new()
                .fill(bg_card)
                .stroke(Stroke::new(1.0, border_color))
                .corner_radius(CornerRadius::same(8))
                .inner_margin(Margin::same(14))
                .show(ui, |ui| {
                    ui.heading(RichText::new("Unified Firmware & Bootloader Flash").size(17.0).strong().color(text_main));
                    ui.add_space(6.0);

                    ui.horizontal_wrapped(|ui| {
                        ui.label(RichText::new("Programmer / Bus:").color(text_muted));
                        egui::ComboBox::from_id_salt("unified_flash_transport_cb")
                            .selected_text(match self.unified_flash_transport {
                                0 => "probe-rs SWD",
                                1 => "UART (Katapult)",
                                2 => "I2C / I3C Bus",
                                _ => "CAN Bus",
                            })
                            .width(170.0)
                            .show_ui(ui, |ui| {
                                ui.selectable_value(&mut self.unified_flash_transport, 0, "probe-rs SWD");
                                ui.selectable_value(&mut self.unified_flash_transport, 1, "UART (Katapult)");
                                ui.selectable_value(&mut self.unified_flash_transport, 2, "I2C / I3C Bus");
                                ui.selectable_value(&mut self.unified_flash_transport, 3, "CAN Bus");
                            });

                        ui.checkbox(&mut self.unified_preserve_nvm, "Preserve Calibration (NVM)");
                    });

                    ui.add_space(6.0);
                    ui.horizontal_wrapped(|ui| {
                        ui.label(RichText::new("Target MCU:").color(text_muted));
                        ui.text_edit_singleline(&mut self.app_flasher.chip_name);
                        ui.label(RichText::new("Bootloader Image:").color(text_muted));
                        ui.text_edit_singleline(&mut self.bootloader_flasher.bootloader_bin);
                    });

                    if self.unified_flash_transport == 2 {
                        ui.add_space(6.0);
                        ui.horizontal_wrapped(|ui| {
                            ui.label(RichText::new("Static I2C Address:").color(text_muted));
                            let mut addr = self.bootloader_flasher.static_addr as i32;
                            if ui.add(egui::DragValue::new(&mut addr).range(0x08..=0x77).hexadecimal(2, false, true)).changed() {
                                self.bootloader_flasher.static_addr = addr as u8;
                            }
                            ui.label(
                                RichText::new("BBADDR01 slot (flash_bareboot_swd.py --addr); handed to BareFOC via SoftResetMailbox")
                                    .size(10.0)
                                    .color(text_muted),
                            );
                        });
                    }

                    ui.add_space(10.0);
                    ui.horizontal_wrapped(|ui| {
                        if !is_bareboot {
                            let app_btn = egui::Button::new(
                                RichText::new("Flash BareFOC App").size(13.0).strong().color(theme.primary_content()),
                            )
                            .fill(theme.primary())
                            .stroke(Stroke::new(1.0, theme.primary()))
                            .corner_radius(CornerRadius::same(6));
                            if ui.add_sized([160.0, 36.0], app_btn).clicked() {
                                self.app_flasher.flash_in_progress = true;
                                self.app_flasher.logs.push(format!(
                                    "[flash] Deploying BareFOC app for {} (preserve_nvm={})",
                                    self.app_flasher.chip_name, self.unified_preserve_nvm
                                ));
                                worker.send(WorkerCommand::MakeFlash {
                                    manifest_path: "bareFOC/Cargo.toml".to_string(),
                                    target_bin: None,
                                    preserve_nvm: self.unified_preserve_nvm,
                                    chip_name: self.app_flasher.chip_name.clone(),
                                });
                            }
                        }

                        let boot_fill = if is_bareboot { theme.primary() } else { theme.base_100() };
                        let boot_fg = if is_bareboot { theme.primary_content() } else { text_main };
                        let boot_btn = egui::Button::new(
                            RichText::new("Flash Bootloader").size(13.0).strong().color(boot_fg),
                        )
                        .fill(boot_fill)
                        .stroke(Stroke::new(1.0, border_color))
                        .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([150.0, 36.0], boot_btn).clicked() {
                            self.bootloader_flasher.flash_in_progress = true;
                            self.app_flasher.logs.push(format!(
                                "[bootloader] Flashing {} to {}",
                                self.bootloader_flasher.bootloader_bin, self.app_flasher.chip_name
                            ));
                            worker.send(WorkerCommand::MakeFlash {
                                manifest_path: "bareBoot/Cargo.toml".to_string(),
                                target_bin: Some(self.bootloader_flasher.bootloader_bin.clone()),
                                preserve_nvm: self.unified_preserve_nvm,
                                chip_name: self.app_flasher.chip_name.clone(),
                            });
                        }

                        if !is_bareboot {
                            let export_btn = egui::Button::new(
                                RichText::new("Export Settings to TOML").size(12.5).color(text_main),
                            )
                            .fill(theme.base_100())
                            .stroke(Stroke::new(1.0, border_color))
                            .corner_radius(CornerRadius::same(6));
                            if ui.add_sized([175.0, 36.0], export_btn).clicked() {
                                let matched = discovered_boards
                                    .iter()
                                    .find(|b| b.config.board.name == self.selected_bsp_name);
                                let cfg_path = matched
                                    .and_then(|b| b.path.as_ref())
                                    .map(|p| p.to_string_lossy().to_string())
                                    .unwrap_or_else(|| format!("bareFOC/examples/{}/barefoc.cfg", self.selected_bsp_name));
                                #[cfg(target_arch = "wasm32")]
                                {
                                    let content = matched
                                        .and_then(|b| b.raw_cfg.as_deref())
                                        .unwrap_or(&self.cfg_editor.content);
                                    let _ = crate::bsp::discovery::trigger_browser_download("barefoc.cfg", content);
                                    self.app_flasher.logs.push("[export] Triggered browser download of barefoc.cfg".to_string());
                                }
                                #[cfg(not(target_arch = "wasm32"))]
                                {
                                    self.app_flasher.logs.push(format!("[export] Exporting live settings to {cfg_path}"));
                                    worker.send(WorkerCommand::ExportLiveSettingsToCfg {
                                        node_id: 1,
                                        bsp_name: self.selected_bsp_name.clone(),
                                        cfg_path,
                                    });
                                }
                            }
                            if ui.button("Backup Runtime INI").clicked() {
                                let ini_path = bare_bsp::runtime_profile_filename(&self.selected_bsp_name, "default");
                                self.app_flasher.logs.push(format!("[ini-backup] Backing up runtime INI to {ini_path}"));
                                worker.send(WorkerCommand::BackupRuntimeProfileIni {
                                    node_id: 1,
                                    board_name: self.selected_bsp_name.clone(),
                                    profile_name: "default".to_string(),
                                    ini_path: Some(ini_path),
                                });
                            }
                            if ui.button("Restore Runtime INI").clicked() {
                                let ini_path = if self.cfg_editor.is_runtime_profile {
                                    self.cfg_editor.file_path.clone()
                                } else {
                                    bare_bsp::runtime_profile_filename(&self.selected_bsp_name, "default")
                                };
                                self.app_flasher.logs.push(format!("[ini-restore] Restoring runtime INI from {ini_path}"));
                                worker.send(WorkerCommand::RestoreRuntimeProfileIni {
                                    node_id: 1,
                                    ini_path,
                                    save_to_flash: true,
                                });
                            }
                        }
                    });
                });

            ui.add_space(8.0);
            ui.label(RichText::new("Build & Flash Console").strong().color(text_main));
            let log_h = (ui.available_height() - 16.0).max(160.0);
            Frame::new()
                .fill(theme.base_200())
                .stroke(Stroke::new(1.0, border_color))
                .corner_radius(CornerRadius::same(8))
                .inner_margin(Margin::same(8))
                .show(ui, |ui| {
                    egui::ScrollArea::vertical()
                        .max_height(log_h)
                        .stick_to_bottom(true)
                        .show(ui, |ui| {
                            for line in &self.app_flasher.logs {
                                ui.label(RichText::new(line).monospace().size(12.0).color(text_muted));
                            }
                        });
                });
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn auto_detects_barefoc_and_bareboot_from_cfg() {
        let foc_cfg = cfg_editor::DEFAULT_MINIATA_SAMPLE;
        assert_eq!(detect_project_kind("barefoc.cfg", foc_cfg), ProjectKind::Barefoc);

        let boot_cfg = r#"
[board]
name: miniata-boot
family: stm32h5
mcu: stm32h503kbu6
system_clock_hz: 250000000

[bareboot]
boot_window_ms: 250
transport: uart
"#;
        assert_eq!(detect_project_kind("bareboot.cfg", boot_cfg), ProjectKind::Bareboot);
        assert_eq!(detect_project_kind("untitled.cfg", boot_cfg), ProjectKind::Bareboot);
    }

    #[test]
    fn sync_from_cfg_populates_flasher_and_host_comm() {
        let mut setup = SetupState::new_synced();
        assert_eq!(setup.project_kind, ProjectKind::Barefoc);
        assert_eq!(setup.selected_bsp_name, "miniata-stm32h5");
        assert_eq!(setup.app_flasher.chip_name, "stm32h503kbu6");
        assert_eq!(setup.host_comm.uart_baud, 250000);
        assert_eq!(setup.bootloader_flasher.bootloader_bin, "katapult_uart.bin");

        setup.cfg_editor.load_raw(
            "custom/bareboot.cfg",
            r#"
[board]
name: custom-boot
family: stm32g4
mcu: stm32g431cb
system_clock_hz: 170000000

[bareboot]
boot_window_ms: 300
transport: can
"#
            .to_string(),
        );
        setup.sync_from_cfg();
        assert_eq!(setup.project_kind, ProjectKind::Bareboot);
        assert_eq!(setup.bootloader_flasher.target_chip, "stm32g431cb");
    }
}
