//! Stage 2: Unified Board & Flash Workspace with `.cfg`-Driven Auto-Detection.
//!
//! Automatically detects `ProjectKind::Barefoc` vs `ProjectKind::Bareboot` from
//! the active Klipper-style `.cfg` and keeps all three sub-views synchronized:
//! 1. `Flash`: Clean 1-click firmware deploy + collapsible Bootloader & INI tools
//! 2. `OverviewBus`: MCU pinout verification + host communication bus settings
//! 3. `CfgConfig`: Full Klipper-style `barefoc.cfg` / `bareboot.cfg` editor

pub mod app_flasher;
pub mod board_pins;
pub mod bootloader_flasher;
pub mod cfg_editor;
pub mod host_comm;

use egui::{CornerRadius, Frame, Margin, RichText, Stroke, Ui};
use bareconfig_core::bsp::discovery::DiscoveredBoard;
use bareconfig_core::bsp::schema::{
    parse_bareboot_cfg, parse_barefoc_cfg, BarebootCfgConfig, BarefocBoardConfig,
};
use bareconfig_core::engine::worker::{TransportConfig, WorkerCommand, WorkerHandles};
use crate::icons;
use crate::theme::ThemeMode;
use crate::ui_kit;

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

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SetupAction {
    None,
    ContinueToCalibrate,
    BoardConfigUpdated,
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
    Flash,
    OverviewBus,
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
    pub show_bootloader_tools: bool,
    pub show_flash_logs: bool,
    pub active_node_id: u8,
}

impl SetupState {
    /// Board-neutral startup state: no board profile is pre-loaded until detected from
    /// connected hardware, chosen for a blank board, or launched in Offline Simulation.
    pub fn new_empty() -> Self {
        Self {
            unified_preserve_nvm: true,
            ..Self::default()
        }
    }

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

                    let mut buses = Vec::with_capacity(cfg.communication.len());
                    let mut default_idx = 0usize;
                    for (idx, (name, comm)) in cfg.communication.iter().enumerate() {
                        let proto = comm.protocol.to_ascii_lowercase();
                        if comm.bootloader {
                            default_idx = idx;
                        }
                        let (tx_scl_pin, rx_sda_pin) = match proto.as_str() {
                            "i2c" | "i3c" => (
                                comm.scl_pin.as_ref().map(|p| p.to_klipper_string()).unwrap_or_default(),
                                comm.sda_pin.as_ref().map(|p| p.to_klipper_string()).unwrap_or_default(),
                            ),
                            "spi" => (
                                comm.sck_pin.as_ref().map(|p| format!("SCK {}", p.to_klipper_string())).unwrap_or_default(),
                                format!(
                                    "MISO {} / MOSI {}",
                                    comm.miso_pin.as_ref().map(|p| p.to_klipper_string()).unwrap_or_else(|| "—".to_string()),
                                    comm.mosi_pin.as_ref().map(|p| p.to_klipper_string()).unwrap_or_else(|| "—".to_string()),
                                ),
                            ),
                            "uart-single-wire" if comm.data_pin.is_some() => (
                                comm.data_pin.as_ref().map(|p| format!("DATA {}", p.to_klipper_string())).unwrap_or_default(),
                                String::new(),
                            ),
                            "uart-multibus" | "uart-single-wire" | "rs485" => (
                                comm.tx_pin.as_ref().map(|p| p.to_klipper_string()).unwrap_or_default(),
                                comm.rx_pin.as_ref().map(|p| p.to_klipper_string()).unwrap_or_default(),
                            ),
                            _ => (
                                comm.tx_pin.as_ref().map(|p| p.to_klipper_string()).unwrap_or_default(),
                                comm.rx_pin.as_ref().map(|p| p.to_klipper_string()).unwrap_or_default(),
                            ),
                        };
                        let role = if comm.bootloader {
                            host_comm::BusRole::Host
                        } else {
                            match comm.role.to_ascii_lowercase().as_str() {
                                "master" => host_comm::BusRole::Sensor,
                                "target" | "both" => host_comm::BusRole::Host,
                                _ => host_comm::BusRole::Unconfigured,
                            }
                        };
                        let default_bitrate = match proto.as_str() {
                            "can" => 1_000_000,
                            "i2c" | "i3c" => 400_000,
                            "spi" => 1_000_000,
                            _ => 250_000,
                        };
                        let bitrate = comm.bitrate.unwrap_or(default_bitrate);
                        let speed_khz = if matches!(proto.as_str(), "i2c" | "i3c") && bitrate >= 1000 {
                            bitrate / 1000
                        } else {
                            400
                        };
                        buses.push(host_comm::ConfiguredHostBus {
                            name: name.clone(),
                            protocol: proto,
                            peripheral: comm.peripheral.clone().unwrap_or_default(),
                            bootloader: comm.bootloader,
                            bitrate,
                            address: comm.address.unwrap_or(0x30),
                            node_id: cfg.defaults.node_id,
                            tx_scl_pin,
                            rx_sda_pin,
                            speed_khz,
                            enabled: role != host_comm::BusRole::Unconfigured,
                            role,
                        });
                    }
                    self.host_comm.configured_buses = buses;
                    self.host_comm.selected_bus_idx = default_idx;
                    self.host_comm.sync_active_from_selected();

                    if let Some((_, comm)) = cfg
                        .communication
                        .iter()
                        .find(|(_, c)| c.bootloader)
                        .or_else(|| cfg.communication.iter().next())
                    {
                        let proto = comm.protocol.to_ascii_lowercase();
                        match proto.as_str() {
                            "i2c" | "i3c" => {
                                if let Some(addr) = comm.address {
                                    self.bootloader_flasher.static_addr = addr;
                                }
                                self.unified_flash_transport = 2;
                            }
                            "can" => {
                                self.unified_flash_transport = 3;
                            }
                            "usb" => {
                                self.unified_flash_transport = 0;
                            }
                            _ => {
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
                    let mut buses = Vec::with_capacity(cfg.communication.len());
                    let mut default_idx = 0usize;
                    for (idx, (name, comm)) in cfg.communication.iter().enumerate() {
                        let proto = comm.protocol.to_ascii_lowercase();
                        if comm.bootloader {
                            default_idx = idx;
                        }
                        let (tx_scl_pin, rx_sda_pin) = match proto.as_str() {
                            "i2c" | "i3c" => (
                                comm.scl_pin.as_ref().map(|p| p.to_klipper_string()).unwrap_or_default(),
                                comm.sda_pin.as_ref().map(|p| p.to_klipper_string()).unwrap_or_default(),
                            ),
                            _ => (
                                comm.tx_pin.as_ref().map(|p| p.to_klipper_string()).unwrap_or_default(),
                                comm.rx_pin.as_ref().map(|p| p.to_klipper_string()).unwrap_or_default(),
                            ),
                        };
                        let default_bitrate = match proto.as_str() {
                            "can" => 1_000_000,
                            "i2c" | "i3c" => 400_000,
                            _ => 250_000,
                        };
                        let bitrate = comm.bitrate.unwrap_or(default_bitrate);
                        let speed_khz = if matches!(proto.as_str(), "i2c" | "i3c") && bitrate >= 1000 {
                            bitrate / 1000
                        } else {
                            400
                        };
                        let role = if comm.bootloader {
                            host_comm::BusRole::Host
                        } else {
                            match comm.role.to_ascii_lowercase().as_str() {
                                "master" => host_comm::BusRole::Sensor,
                                "target" | "both" => host_comm::BusRole::Host,
                                _ => host_comm::BusRole::Unconfigured,
                            }
                        };
                        buses.push(host_comm::ConfiguredHostBus {
                            name: name.clone(),
                            protocol: proto,
                            peripheral: comm.peripheral.clone().unwrap_or_default(),
                            bootloader: comm.bootloader,
                            bitrate,
                            address: comm.address.unwrap_or(0x30),
                            node_id: 1,
                            tx_scl_pin,
                            rx_sda_pin,
                            speed_khz,
                            enabled: role != host_comm::BusRole::Unconfigured,
                            role,
                        });
                    }
                    self.host_comm.configured_buses = buses;
                    self.host_comm.selected_bus_idx = default_idx;
                    self.host_comm.sync_active_from_selected();

                    if let Some(comm) = cfg
                        .communication
                        .values()
                        .find(|c| c.bootloader)
                        .or_else(|| cfg.communication.values().next())
                    {
                        match comm.protocol.to_ascii_lowercase().as_str() {
                            "i2c" | "i3c" => {
                                if let Some(addr) = comm.address {
                                    self.bootloader_flasher.static_addr = addr;
                                }
                                self.unified_flash_transport = 2;
                            }
                            "can" => {
                                self.unified_flash_transport = 3;
                            }
                            "usb" => {
                                self.unified_flash_transport = 0;
                            }
                            _ => {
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

    fn trigger_primary_flash(&mut self, worker: &WorkerHandles) {
        let is_bareboot = self.project_kind == ProjectKind::Bareboot;
        self.show_flash_logs = true;
        if is_bareboot {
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
        } else {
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

    pub fn trigger_apply_bus(&mut self, worker: &WorkerHandles) {
        let cfg = match self.host_comm.active_bus {
            1 => {
                if self.host_comm.host_protocol.eq_ignore_ascii_case("i3c") {
                    TransportConfig::I3c {
                        bus: "/dev/i3c-0".to_string(),
                        address: self.host_comm.i2c_address,
                    }
                } else {
                    TransportConfig::I2c {
                        bus: "/dev/i2c-1".to_string(),
                        address: self.host_comm.i2c_address,
                    }
                }
            }
            2 => TransportConfig::Can {
                interface: "can0".to_string(),
                bitrate: self.host_comm.can_bitrate,
            },
            3 => {
                self.app_flasher.logs.push(
                    "[bus] Native USB transport is not yet implemented; select UART, I2C/I3C, or CAN.".to_string(),
                );
                return;
            }
            _ => TransportConfig::Serial {
                port: "/dev/ttyACM0".to_string(),
                baud: self.host_comm.uart_baud,
            },
        };
        worker.send(WorkerCommand::Connect(cfg));
    }

    fn render_target_strip(
        &mut self,
        ui: &mut Ui,
        discovered_boards: &[DiscoveredBoard],
        theme: &ThemeMode,
        content_w: f32,
        node_verified: bool,
    ) -> bool {
        let mut board_changed = false;
        let is_bareboot = self.project_kind == ProjectKind::Bareboot;
        let mode_label = if is_bareboot { "BareBOOT Target" } else { "Board Profile" };
        let mode_color = if is_bareboot {
            theme.accent_bareboot()
        } else {
            theme.accent_barefoc()
        };
        let mode_icon = if is_bareboot { "bolt" } else { "cpu" };
        let text_muted = theme.text_muted();

        Frame::new()
            .fill(theme.base_200())
            .stroke(Stroke::new(1.0, theme.base_300()))
            .corner_radius(CornerRadius::same(ui_kit::CARD_RADIUS))
            .inner_margin(Margin::symmetric(14, 8))
            .show(ui, |ui| {
                let inner_w = (content_w - 30.0).max(200.0);
                ui.set_width(inner_w);
                ui.set_max_width(inner_w);
                ui.horizontal_wrapped(|ui| {
                    icons::render_icon(ui, mode_icon, 15.0, mode_color);
                    ui.label(RichText::new(mode_label).size(12.5).strong().color(mode_color));

                    egui::ComboBox::from_id_salt("setup_active_target_cb")
                        .selected_text(if self.selected_bsp_name.is_empty() {
                            "Choose a board...".to_string()
                        } else {
                            self.selected_bsp_name.clone()
                        })
                        .width(175.0)
                        .show_ui(ui, |ui| {
                            for entry in discovered_boards {
                                let name = &entry.config.board.name;
                                if ui
                                    .selectable_label(
                                        self.selected_bsp_name == *name,
                                        format!("{name} ({})", entry.config.board.mcu),
                                    )
                                    .clicked()
                                {
                                    if let Some(path) = &entry.path {
                                        let _ = self.cfg_editor.load_file(&path.to_string_lossy());
                                    } else if let Some(raw) = &entry.raw_cfg {
                                        self.cfg_editor.load_raw(
                                            &format!("bareFOC/examples/{name}/barefoc.cfg"),
                                            raw.clone(),
                                        );
                                    }
                                    self.sync_from_cfg();
                                    board_changed = true;
                                }
                            }
                        });

                    if let Some(cfg) = &self.parsed_barefoc {
                        let motor_count: usize = cfg
                            .motor_driver_slots()
                            .iter()
                            .map(|(_, md)| md.channel_count().max(1))
                            .sum::<usize>()
                            .max(1);
                        let sensor_count = cfg.sensor.len().max(1);
                        ui.label(
                            RichText::new(format!(
                                "{}  ·  {} KB Flash  ·  {}M / {}S",
                                cfg.board.mcu,
                                cfg.memory.flash_size / 1024,
                                motor_count,
                                sensor_count
                            ))
                            .monospace()
                            .size(11.5)
                            .color(text_muted),
                        );
                    } else if let Some(cfg) = &self.parsed_bareboot {
                        ui.label(
                            RichText::new(format!(
                                "{}  ·  {} MHz",
                                cfg.board.mcu,
                                cfg.board.system_clock_hz / 1_000_000
                            ))
                            .monospace()
                            .size(11.5)
                            .color(text_muted),
                        );
                    } else {
                        ui.label(
                            RichText::new("No board profile loaded yet — pick a board or import a .cfg")
                                .size(11.5)
                                .color(text_muted),
                        );
                    }

                    if node_verified {
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            ui.label(
                                RichText::new("Verified Online")
                                    .monospace()
                                    .size(11.5)
                                    .strong()
                                    .color(theme.success()),
                            );
                            icons::render_icon(ui, "check-circle", 14.0, theme.success());
                        });
                    }
                });
            });

        board_changed
    }

    #[allow(clippy::too_many_arguments)]
    pub fn render(
        &mut self,
        ui: &mut Ui,
        available_boards: &[BarefocBoardConfig],
        discovered_boards: &[DiscoveredBoard],
        worker: &WorkerHandles,
        theme: &ThemeMode,
        node_verified: bool,
        active_node_id: u8,
    ) -> SetupAction {
        self.active_node_id = active_node_id;
        let mut action = SetupAction::None;
        let content_w = (ui.available_width() - 4.0).max(260.0);
        let is_bareboot = self.project_kind == ProjectKind::Bareboot;

        // =====================================================================
        // UNIFIED WORKSPACE PAGE HEADER (Primary Action consistently TOP-RIGHT)
        // =====================================================================
        match self.active_page {
            SetupPage::Flash => {
                let busy = self.app_flasher.flash_in_progress || self.bootloader_flasher.flash_in_progress;
                let primary_label = if busy {
                    "Flashing..."
                } else if is_bareboot {
                    "Flash Bootloader"
                } else {
                    "Flash BareFOC Firmware"
                };
                let log_label = if self.show_flash_logs { "Hide Log" } else { "Show Log" };
                let mut trigger_flash = false;
                let mut toggle_logs = false;
                let mut go_calibrate = false;

                ui_kit::workspace_header(
                    ui,
                    theme,
                    content_w,
                    "bolt",
                    if is_bareboot { "Bootloader & Flash" } else { "Firmware & Flash" },
                    "Build and deploy firmware for your target board while safely preserving saved motor calibration.",
                    if busy {
                        Some(("Flash operation in progress...", theme.warning()))
                    } else {
                        None
                    },
                    |ui| {
                        if ui_kit::primary_button(ui, theme, primary_label, !busy).clicked() {
                            trigger_flash = true;
                        }
                        if ui_kit::secondary_button(ui, theme, log_label, true).clicked() {
                            toggle_logs = true;
                        }
                    },
                );
                if trigger_flash {
                    self.trigger_primary_flash(worker);
                }
                if toggle_logs {
                    self.show_flash_logs = !self.show_flash_logs;
                }
                if go_calibrate {
                    action = SetupAction::ContinueToCalibrate;
                }
            }
            SetupPage::OverviewBus => {
                ui_kit::workspace_header(
                    ui,
                    theme,
                    content_w,
                    "cpu",
                    "Board Pins",
                    "Verify MCU alternate-function pin routing and safe boot states.",
                    None,
                    |_| {},
                );
            }
            SetupPage::CfgConfig => {
                let save_label = if self.cfg_editor.dirty {
                    "Save Config *"
                } else {
                    "Save Config"
                };
                let status_col = if self.cfg_editor.is_valid {
                    theme.success()
                } else {
                    theme.error()
                };
                let status_text = self.cfg_editor.validation_status.clone();
                let mut do_save = false;
                let mut do_validate = false;
                let mut go_calibrate = false;

                ui_kit::workspace_header(
                    ui,
                    theme,
                    content_w,
                    "code",
                    "Config (.cfg)",
                    "Edit, validate, and save Klipper-style barefoc.cfg, bareboot.cfg, or runtime INI files.",
                    if status_text.is_empty() {
                        None
                    } else {
                        Some((status_text.as_str(), status_col))
                    },
                    |ui| {
                        if ui_kit::primary_button(ui, theme, save_label, true).clicked() {
                            do_save = true;
                        }
                        if ui_kit::secondary_button(ui, theme, "Validate", true).clicked() {
                            do_validate = true;
                        }
                    },
                );
                if do_save {
                    if let Err(err) = self.cfg_editor.save_file() {
                        self.cfg_editor.validation_status = err;
                        self.cfg_editor.is_valid = false;
                    }
                    self.sync_from_cfg();
                    action = SetupAction::BoardConfigUpdated;
                }
                if do_validate {
                    self.cfg_editor.validate();
                }
                if go_calibrate {
                    action = SetupAction::ContinueToCalibrate;
                }
            }
        }

        ui.add_space(10.0);
        if self.render_target_strip(ui, discovered_boards, theme, content_w, node_verified)
            && action == SetupAction::None
        {
            action = SetupAction::BoardConfigUpdated;
        }

        ui.add_space(10.0);
        if self.render_active_page(ui, available_boards, discovered_boards, worker, theme, content_w)
            && action == SetupAction::None
        {
            action = SetupAction::BoardConfigUpdated;
        }

        action
    }

    fn render_active_page(
        &mut self,
        ui: &mut Ui,
        available_boards: &[BarefocBoardConfig],
        discovered_boards: &[DiscoveredBoard],
        worker: &WorkerHandles,
        theme: &ThemeMode,
        content_w: f32,
    ) -> bool {
        let mut cfg_updated = false;
        match self.active_page {
            SetupPage::Flash => {
                self.render_unified_flash(ui, discovered_boards, worker, theme);
            }
            SetupPage::OverviewBus => {
                self.render_overview_and_bus(ui, available_boards, theme);
            }
            SetupPage::CfgConfig => {
                let prev_content = self.cfg_editor.content.clone();
                let prev_path = self.cfg_editor.file_path.clone();
                cfg_editor::render_cfg_editor(
                    &mut self.cfg_editor,
                    ui,
                    theme,
                    discovered_boards,
                    content_w,
                );
                if self.cfg_editor.content != prev_content || self.cfg_editor.file_path != prev_path {
                    self.sync_from_cfg();
                    cfg_updated = true;
                }
                if self.cfg_editor.runtime_saved {
                    self.cfg_editor.runtime_saved = false;
                    let path = self.cfg_editor.file_path.clone();
                    self.app_flasher
                        .logs
                        .push(format!("[ini-sync] Applying edited runtime INI {path} to board"));
                    worker.send(WorkerCommand::RestoreRuntimeProfileIni {
                        node_id: self.active_node_id,
                        ini_path: path,
                        save_to_flash: true,
                    });
                }
            }
        }
        cfg_updated
    }

    fn render_overview_and_bus(
        &mut self,
        ui: &mut Ui,
        available_boards: &[BarefocBoardConfig],
        theme: &ThemeMode,
    ) {
        let scroll_h = (ui.available_height() - 4.0).max(200.0);
        egui::ScrollArea::vertical()
            .id_salt("setup_overview_bus_scroll")
            .auto_shrink([false, false])
            .max_height(scroll_h)
            .show(ui, |ui| {
                let content_w = (ui.available_width() - 4.0).max(260.0);
                ui.set_max_width(content_w);

                let project_kind = self.project_kind;
                let parsed_bareboot = self.parsed_bareboot.clone();
                let parsed_barefoc = self.parsed_barefoc.clone();
                let selected_bsp_name = self.selected_bsp_name.clone();
                let validation_status = self.cfg_editor.validation_status.clone();

                if project_kind == ProjectKind::Bareboot {
                    ui_kit::section_card_titled(
                        ui,
                        theme,
                        content_w,
                        "BareBOOT Target Overview",
                        "Bootloader target MCU clock and schema summary.",
                        |_| {},
                        |ui, _inner_w| {
                            if let Some(cfg) = &parsed_bareboot {
                                ui.label(
                                    RichText::new(format!(
                                        "MCU: {} ({})  ·  Clock: {} MHz",
                                        cfg.board.mcu,
                                        cfg.board.family,
                                        cfg.board.system_clock_hz / 1_000_000
                                    ))
                                    .monospace()
                                    .size(12.0),
                                );
                                ui.add_space(4.0);
                                ui.label(
                                    RichText::new(format!("Validation: {validation_status}"))
                                        .size(12.0)
                                        .color(theme.text_muted()),
                                );
                            } else {
                                ui.label(
                                    RichText::new(&validation_status).color(theme.warning()),
                                );
                            }
                        },
                    );
                } else {
                    let selected_board = parsed_barefoc.as_ref().or_else(|| {
                        available_boards.iter().find(|b| {
                            !selected_bsp_name.is_empty()
                                && (b.board.name == selected_bsp_name
                                    || b.board.name.contains(&selected_bsp_name))
                        })
                    });
                    board_pins::render_board_pins(ui, selected_board, theme, content_w);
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
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();
        let is_bareboot = self.project_kind == ProjectKind::Bareboot;

        egui::ScrollArea::vertical()
            .id_salt("setup_unified_flash_scroll")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                let content_w = (ui.available_width() - 4.0).max(260.0);
                ui.set_max_width(content_w);

                // Primary Deploy Settings Card (Primary Flash CTA lives consistently in top-right header)
                let tools_label = if self.show_bootloader_tools {
                    "Hide Bootloader & Backup Tools"
                } else {
                    "Bootloader & Backup Tools"
                };
                let mut toggle_tools = false;

                ui_kit::section_card_titled(
                    ui,
                    theme,
                    content_w,
                    "Deploy Settings",
                    "Choose flash transport, target MCU, and calibration retention policy.",
                    |ui| {
                        if ui_kit::compact_button(ui, theme, tools_label, self.show_bootloader_tools)
                            .clicked()
                        {
                            toggle_tools = true;
                        }
                    },
                    |ui, _inner_w| {
                        ui.horizontal_wrapped(|ui| {
                            ui.label(RichText::new("Flash Method:").color(text_muted));
                            egui::ComboBox::from_id_salt("unified_flash_transport_cb")
                                .selected_text(match self.unified_flash_transport {
                                    0 => "SWD Probe (probe-rs)",
                                    1 => "USB Serial (UART)",
                                    2 => "I2C / I3C Bus",
                                    _ => "CAN Bus",
                                })
                                .width(175.0)
                                .show_ui(ui, |ui| {
                                    ui.selectable_value(&mut self.unified_flash_transport, 0, "SWD Probe (probe-rs)");
                                    ui.selectable_value(&mut self.unified_flash_transport, 1, "USB Serial (UART)");
                                    ui.selectable_value(&mut self.unified_flash_transport, 2, "I2C / I3C Bus");
                                    ui.selectable_value(&mut self.unified_flash_transport, 3, "CAN Bus");
                                });

                            ui.add_space(10.0);
                            ui.label(RichText::new("Target MCU:").color(text_muted));
                            ui.add(egui::TextEdit::singleline(&mut self.app_flasher.chip_name).desired_width(155.0));
                        });

                        if self.unified_flash_transport == 2 {
                            ui.add_space(8.0);
                            ui.horizontal_wrapped(|ui| {
                                ui.label(RichText::new("Static I2C Address:").color(text_muted));
                                let mut addr = self.bootloader_flasher.static_addr as i32;
                                if ui
                                    .add(
                                        egui::DragValue::new(&mut addr)
                                            .range(0x08..=0x77)
                                            .hexadecimal(2, false, true),
                                    )
                                    .changed()
                                {
                                    self.bootloader_flasher.static_addr = addr as u8;
                                }
                                ui.label(
                                    RichText::new("7-bit address provisioned in bootloader slot")
                                        .size(11.5)
                                        .color(text_muted),
                                );
                            });
                        }

                        ui.add_space(10.0);
                        ui.checkbox(
                            &mut self.unified_preserve_nvm,
                            RichText::new("Keep existing motor calibration (recommended)")
                                .size(13.0)
                                .color(text_main),
                        );
                        ui.label(
                            RichText::new(if self.unified_preserve_nvm {
                                "Updates firmware code only. Saved zero angle, direction, and PID gains stay intact."
                            } else {
                                "Warning: erases saved calibration and resets board parameters to barefoc.cfg defaults."
                            })
                            .size(11.5)
                            .color(if self.unified_preserve_nvm {
                                theme.success()
                            } else {
                                theme.warning()
                            }),
                        );
                    },
                );

                if toggle_tools {
                    self.show_bootloader_tools = !self.show_bootloader_tools;
                }

                // Collapsible Bootloader & Runtime Profile Backup Drawer
                if self.show_bootloader_tools {
                    ui.add_space(ui_kit::COL_GAP);
                    ui_kit::section_card_titled(
                        ui,
                        theme,
                        content_w,
                        "Bootloader & Runtime Profile Backups",
                        "Flash BareBoot bootloader or export / backup / restore runtime profiles.",
                        |_| {},
                        |ui, _inner_w| {
                            ui.horizontal_wrapped(|ui| {
                                ui.spacing_mut().item_spacing.x = 8.0;
                                ui.label(RichText::new("Bootloader Image:").color(text_muted));
                                ui.add(
                                    egui::TextEdit::singleline(&mut self.bootloader_flasher.bootloader_bin)
                                        .desired_width(240.0),
                                );
                                if ui_kit::secondary_button(ui, theme, "Flash Bootloader", true)
                                    .clicked()
                                {
                                    self.show_flash_logs = true;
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
                            });

                            if !is_bareboot {
                                ui.add_space(10.0);
                                ui.horizontal_wrapped(|ui| {
                                    ui.spacing_mut().item_spacing.x = 8.0;
                                    if ui_kit::secondary_button(ui, theme, "Export Config (.cfg)", true)
                                        .clicked()
                                    {
                                        self.show_flash_logs = true;
                                        let matched = discovered_boards
                                            .iter()
                                            .find(|b| b.config.board.name == self.selected_bsp_name);
                                        #[cfg(not(target_arch = "wasm32"))]
                                        let cfg_path = matched
                                            .and_then(|b| b.path.as_ref())
                                            .map(|p| p.to_string_lossy().to_string())
                                            .unwrap_or_else(|| {
                                                format!("bareFOC/examples/{}/barefoc.cfg", self.selected_bsp_name)
                                            });
                                        #[cfg(target_arch = "wasm32")]
                                        {
                                            let content = matched
                                                .and_then(|b| b.raw_cfg.as_deref())
                                                .unwrap_or(&self.cfg_editor.content);
                                            let _ = bareconfig_core::bsp::discovery::trigger_browser_download(
                                                "barefoc.cfg",
                                                content,
                                            );
                                            self.app_flasher
                                                .logs
                                                .push("[export] Downloaded barefoc.cfg".to_string());
                                        }
                                        #[cfg(not(target_arch = "wasm32"))]
                                        {
                                            self.app_flasher
                                                .logs
                                                .push(format!("[export] Exporting live settings to {cfg_path}"));
                                            worker.send(WorkerCommand::ExportLiveSettingsToCfg {
                                                node_id: self.active_node_id,
                                                bsp_name: self.selected_bsp_name.clone(),
                                                cfg_path,
                                            });
                                        }
                                    }

                                    if ui_kit::secondary_button(ui, theme, "Backup Runtime INI", true)
                                        .clicked()
                                    {
                                        self.show_flash_logs = true;
                                        let ini_path = bare_bsp::runtime_profile_filename(
                                            &self.selected_bsp_name,
                                            "default",
                                        );
                                        self.app_flasher
                                            .logs
                                            .push(format!("[ini-backup] Backing up runtime INI to {ini_path}"));
                                        worker.send(WorkerCommand::BackupRuntimeProfileIni {
                                            node_id: self.active_node_id,
                                            board_name: self.selected_bsp_name.clone(),
                                            profile_name: "default".to_string(),
                                            ini_path: Some(ini_path),
                                        });
                                    }

                                    if ui_kit::secondary_button(ui, theme, "Restore Runtime INI", true)
                                        .clicked()
                                    {
                                        self.show_flash_logs = true;
                                        let ini_path = if self.cfg_editor.is_runtime_profile {
                                            self.cfg_editor.file_path.clone()
                                        } else {
                                            bare_bsp::runtime_profile_filename(
                                                &self.selected_bsp_name,
                                                "default",
                                            )
                                        };
                                        self.app_flasher
                                            .logs
                                            .push(format!("[ini-restore] Restoring runtime INI from {ini_path}"));
                                        worker.send(WorkerCommand::RestoreRuntimeProfileIni {
                                            node_id: self.active_node_id,
                                            ini_path,
                                            save_to_flash: true,
                                        });
                                    }
                                });
                            }
                        },
                    );
                }

                // Collapsible Build & Flash Log Console
                if self.show_flash_logs {
                    ui.add_space(ui_kit::COL_GAP);
                    ui_kit::section_card_titled(
                        ui,
                        theme,
                        content_w,
                        "Build & Flash Log",
                        "",
                        |_| {},
                        |ui, _inner_w| {
                            egui::ScrollArea::vertical()
                                .max_height(180.0)
                                .stick_to_bottom(true)
                                .show(ui, |ui| {
                                    if self.app_flasher.logs.is_empty() {
                                        ui.label(
                                            RichText::new("No flash output yet.")
                                                .monospace()
                                                .size(11.5)
                                                .color(text_muted),
                                        );
                                    } else {
                                        for line in &self.app_flasher.logs {
                                            ui.label(
                                                RichText::new(line)
                                                    .monospace()
                                                    .size(11.5)
                                                    .color(text_muted),
                                            );
                                        }
                                    }
                                });
                        },
                    );
                }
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
