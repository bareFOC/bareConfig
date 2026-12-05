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
                    if let Some(comm) = cfg
                        .communication
                        .values()
                        .find(|c| c.bootloader)
                        .or_else(|| cfg.communication.values().next())
                    {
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

    #[allow(clippy::too_many_arguments)]
    pub fn render(
        &mut self,
        ui: &mut Ui,
        available_boards: &[BarefocBoardConfig],
        discovered_boards: &[DiscoveredBoard],
        worker: &WorkerHandles,
        theme: &ThemeMode,
        node_verified: bool,
    ) -> SetupAction {
        let mut action = SetupAction::None;
        let bg_card = theme.base_200();
        let border_color = theme.base_300();
        let text_muted = theme.text_muted();

        let is_bareboot = self.project_kind == ProjectKind::Bareboot;
        let mode_label = if is_bareboot { "BareBOOT Target" } else { "BareFOC Board" };
        let mode_color = if is_bareboot {
            theme.accent_bareboot()
        } else {
            theme.accent_barefoc()
        };
        let mode_icon = if is_bareboot { "bolt" } else { "cpu" };

        let avail_w = ui.available_width().max(260.0);

        // Optional Skip-to-Calibrate Readiness Banner when controller is already verified
        if node_verified {
            Frame::new()
                .fill(bg_card)
                .stroke(Stroke::new(1.0, theme.success()))
                .corner_radius(CornerRadius::same(8))
                .inner_margin(Margin::symmetric(14, 10))
                .show(ui, |ui| {
                    let inner_w = (avail_w - 30.0).max(200.0);
                    ui.set_width(inner_w);
                    ui.set_max_width(inner_w);
                    let render_skip_btn = |ui: &mut Ui, action: &mut SetupAction| {
                        let skip_btn = egui::Button::new(
                            RichText::new("Continue to Board Setup")
                                .size(12.5)
                                .strong()
                                .color(theme.primary_content()),
                        )
                        .fill(theme.primary())
                        .stroke(Stroke::new(1.0, theme.primary()))
                        .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([178.0, 32.0], skip_btn).clicked() {
                            *action = SetupAction::ContinueToCalibrate;
                        }
                    };
                    if inner_w >= 660.0 {
                        ui.horizontal(|ui| {
                            icons::render_icon(ui, "check-circle", 18.0, theme.success());
                            ui.add_space(4.0);
                            ui.allocate_ui(egui::Vec2::new((inner_w - 220.0).max(160.0), 0.0), |ui| {
                                ui.vertical(|ui| {
                                    ui.label(
                                        RichText::new("Board firmware is online and verified")
                                            .size(13.5)
                                            .strong()
                                            .color(theme.success()),
                                    );
                                    ui.label(
                                        RichText::new("Already flashed? Continue to Board Setup to configure drivers, map sensors, and auto-align.")
                                            .size(11.5)
                                            .color(text_muted),
                                    );
                                });
                            });
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                render_skip_btn(ui, &mut action);
                            });
                        });
                    } else {
                        ui.horizontal(|ui| {
                            icons::render_icon(ui, "check-circle", 18.0, theme.success());
                            ui.label(
                                RichText::new("Board firmware is online and verified")
                                    .size(13.5)
                                    .strong()
                                    .color(theme.success()),
                            );
                        });
                        ui.label(
                            RichText::new("Already flashed? Continue to Board Setup or update firmware below.")
                                .size(11.5)
                                .color(text_muted),
                        );
                        ui.add_space(6.0);
                        render_skip_btn(ui, &mut action);
                    }
                });
            ui.add_space(8.0);
        }

        // Compact Target Header Strip (sub-pages live in Global Left Sidebar)
        Frame::new()
            .fill(bg_card)
            .stroke(Stroke::new(1.0, border_color))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::symmetric(12, 8))
            .show(ui, |ui| {
                let inner_w = (avail_w - 26.0).max(200.0);
                ui.set_width(inner_w);
                ui.set_max_width(inner_w);
                ui.horizontal_wrapped(|ui| {
                    icons::render_icon(ui, mode_icon, 16.0, mode_color);
                    ui.label(RichText::new(mode_label).size(13.0).strong().color(mode_color));

                    egui::ComboBox::from_id_salt("setup_active_target_cb")
                        .selected_text(if self.selected_bsp_name.is_empty() {
                            "Custom Config".to_string()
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
                                    action = SetupAction::BoardConfigUpdated;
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
                    }
                });
            });

        ui.add_space(10.0);
        if self.render_active_page(ui, available_boards, discovered_boards, worker, theme)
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
    ) -> bool {
        let mut cfg_updated = false;
        match self.active_page {
            SetupPage::Flash => {
                self.render_unified_flash(ui, discovered_boards, worker, theme);
            }
            SetupPage::OverviewBus => {
                self.render_overview_and_bus(ui, available_boards, worker, theme);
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
                    cfg_updated = true;
                }
                if self.cfg_editor.runtime_saved {
                    self.cfg_editor.runtime_saved = false;
                    let path = self.cfg_editor.file_path.clone();
                    self.app_flasher
                        .logs
                        .push(format!("[ini-sync] Applying edited runtime INI {path} to board"));
                    worker.send(WorkerCommand::RestoreRuntimeProfileIni {
                        node_id: 1,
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
                            ui.label(RichText::new("BareBOOT Bootloader Target Overview").size(16.0).strong());
                            ui.add_space(4.0);
                            if let Some(cfg) = &self.parsed_bareboot {
                                ui.label(format!(
                                    "MCU: {} ({}) | Clock: {} MHz",
                                    cfg.board.mcu,
                                    cfg.board.family,
                                    cfg.board.system_clock_hz / 1_000_000
                                ));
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
                    RichText::new("Apply Bus & Connect")
                        .size(13.0)
                        .strong()
                        .color(theme.primary_content()),
                )
                .fill(theme.primary())
                .stroke(Stroke::new(1.0, theme.primary()))
                .corner_radius(CornerRadius::same(6));
                if ui.add_sized([175.0, 36.0], apply_btn).clicked() {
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

        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, |ui| {
                // Primary Flash Card
                Frame::new()
                    .fill(bg_card)
                    .stroke(Stroke::new(1.0, border_color))
                    .corner_radius(CornerRadius::same(8))
                    .inner_margin(Margin::same(16))
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            icons::render_icon(ui, "bolt", 18.0, theme.primary());
                            ui.add_space(4.0);
                            ui.label(
                                RichText::new(if is_bareboot {
                                    "Deploy BareBOOT Bootloader"
                                } else {
                                    "Deploy BareFOC Firmware"
                                })
                                .size(16.0)
                                .strong()
                                .color(text_main),
                            );
                        });
                        ui.add_space(4.0);
                        ui.label(
                            RichText::new("Build and flash firmware for your selected board while safely preserving existing motor calibration.")
                                .size(12.5)
                                .color(text_muted),
                        );
                        ui.add_space(12.0);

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
                            ui.add(egui::TextEdit::singleline(&mut self.app_flasher.chip_name).desired_width(150.0));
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

                        ui.add_space(12.0);
                        ui.horizontal_wrapped(|ui| {
                            let primary_label = if self.app_flasher.flash_in_progress || self.bootloader_flasher.flash_in_progress {
                                "Flashing..."
                            } else if is_bareboot {
                                "Flash Bootloader"
                            } else {
                                "Flash BareFOC Firmware"
                            };
                            let busy = self.app_flasher.flash_in_progress || self.bootloader_flasher.flash_in_progress;
                            let flash_btn = egui::Button::new(
                                RichText::new(primary_label)
                                    .size(13.5)
                                    .strong()
                                    .color(theme.primary_content()),
                            )
                            .fill(theme.primary())
                            .stroke(Stroke::new(1.0, theme.primary()))
                            .corner_radius(CornerRadius::same(6));

                            if ui.add_enabled(!busy, flash_btn).clicked() {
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

                            let tools_label = if self.show_bootloader_tools {
                                "Hide Bootloader & Backup Tools"
                            } else {
                                "Bootloader & Backup Tools"
                            };
                            if ui
                                .add(
                                    egui::Button::new(RichText::new(tools_label).size(12.5).color(text_main))
                                        .fill(theme.base_100())
                                        .stroke(Stroke::new(1.0, border_color))
                                        .corner_radius(CornerRadius::same(6)),
                                )
                                .clicked()
                            {
                                self.show_bootloader_tools = !self.show_bootloader_tools;
                            }

                            let log_toggle_label = if self.show_flash_logs {
                                "Hide Log"
                            } else {
                                "Show Build Log"
                            };
                            if ui
                                .add(
                                    egui::Button::new(RichText::new(log_toggle_label).size(12.5).color(text_muted))
                                        .fill(theme.base_100())
                                        .stroke(Stroke::new(1.0, border_color))
                                        .corner_radius(CornerRadius::same(6)),
                                )
                                .clicked()
                            {
                                self.show_flash_logs = !self.show_flash_logs;
                            }
                        });
                    });

                // Collapsible Bootloader & Runtime Profile Backup Drawer
                if self.show_bootloader_tools {
                    ui.add_space(10.0);
                    Frame::new()
                        .fill(bg_card)
                        .stroke(Stroke::new(1.0, border_color))
                        .corner_radius(CornerRadius::same(8))
                        .inner_margin(Margin::same(14))
                        .show(ui, |ui| {
                            ui.label(
                                RichText::new("Bootloader & Runtime Profile Backups")
                                    .size(14.0)
                                    .strong()
                                    .color(text_main),
                            );
                            ui.add_space(6.0);
                            ui.horizontal_wrapped(|ui| {
                                ui.label(RichText::new("Bootloader Image:").color(text_muted));
                                ui.add(
                                    egui::TextEdit::singleline(&mut self.bootloader_flasher.bootloader_bin)
                                        .desired_width(240.0),
                                );
                                let boot_btn = egui::Button::new(
                                    RichText::new("Flash Bootloader (Sector 0)").size(12.5).color(text_main),
                                )
                                .fill(theme.base_100())
                                .stroke(Stroke::new(1.0, border_color))
                                .corner_radius(CornerRadius::same(6));
                                if ui.add_sized([185.0, 32.0], boot_btn).clicked() {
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
                                ui.add_space(8.0);
                                ui.horizontal_wrapped(|ui| {
                                    let export_btn = egui::Button::new(
                                        RichText::new("Export Config (.cfg)").size(12.5).color(text_main),
                                    )
                                    .fill(theme.base_100())
                                    .stroke(Stroke::new(1.0, border_color))
                                    .corner_radius(CornerRadius::same(6));
                                    if ui.add_sized([145.0, 32.0], export_btn).clicked() {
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
                                            let _ = crate::bsp::discovery::trigger_browser_download(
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
                                                node_id: 1,
                                                bsp_name: self.selected_bsp_name.clone(),
                                                cfg_path,
                                            });
                                        }
                                    }

                                    if ui.add_sized([150.0, 32.0], egui::Button::new("Backup Runtime INI")).clicked() {
                                        self.show_flash_logs = true;
                                        let ini_path = bare_bsp::runtime_profile_filename(
                                            &self.selected_bsp_name,
                                            "default",
                                        );
                                        self.app_flasher
                                            .logs
                                            .push(format!("[ini-backup] Backing up runtime INI to {ini_path}"));
                                        worker.send(WorkerCommand::BackupRuntimeProfileIni {
                                            node_id: 1,
                                            board_name: self.selected_bsp_name.clone(),
                                            profile_name: "default".to_string(),
                                            ini_path: Some(ini_path),
                                        });
                                    }

                                    if ui.add_sized([150.0, 32.0], egui::Button::new("Restore Runtime INI")).clicked() {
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
                                            node_id: 1,
                                            ini_path,
                                            save_to_flash: true,
                                        });
                                    }
                                });
                            }
                        });
                }

                // Collapsible Build & Flash Log Console
                if self.show_flash_logs {
                    ui.add_space(10.0);
                    Frame::new()
                        .fill(bg_card)
                        .stroke(Stroke::new(1.0, border_color))
                        .corner_radius(CornerRadius::same(8))
                        .inner_margin(Margin::same(12))
                        .show(ui, |ui| {
                            ui.label(RichText::new("Build & Flash Log").size(13.0).strong().color(text_main));
                            ui.add_space(6.0);
                            egui::ScrollArea::vertical()
                                .max_height(180.0)
                                .stick_to_bottom(true)
                                .show(ui, |ui| {
                                    for line in &self.app_flasher.logs {
                                        ui.label(RichText::new(line).monospace().size(11.5).color(text_muted));
                                    }
                                });
                        });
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
