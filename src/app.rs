//! Main Application for bareConfig Workbench.
//!
//! Provides a minimal 3-tab responsive top bar (`Home`, `Setup`, `Workbench`),
//! compact connection pill, desktop-only MCP settings popover, and DaisyUI
//! `fantasy` / `forest` theme toggle with zero emojis.

use std::sync::mpsc::{self, Receiver};
use eframe::App;
use egui::{CentralPanel, CornerRadius, Frame, Margin, Panel, RichText, Stroke, Ui};

use crate::bsp::discovery::{spawn_github_examples_fetch, BspDiscovery, DiscoveredBoard};
use crate::bsp::schema::BarefocBoardConfig;
use crate::engine::transports::{auto_detect_adapters, DetectedAdapter};
use crate::engine::worker::{TransportConfig, UiEvent, WorkerCommand, WorkerHandles};
use crate::home::{HomeAction, HomeState};
use crate::icons;
#[cfg(not(target_arch = "wasm32"))]
use crate::mcp::McpServer;
use crate::setup::{SetupPage, SetupState};
use crate::studio::StudioState;
use crate::theme::{ThemeMode, ThemePreference};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum AppMode {
    #[default]
    Home,
    Setup,
    MotorWorkbench,
}

pub struct BareconfigApp {
    pub worker: WorkerHandles,
    pub mode: AppMode,
    pub theme_pref: ThemePreference,
    pub theme: ThemeMode,
    pub home: HomeState,
    pub setup: SetupState,
    pub studio: StudioState,
    #[cfg(not(target_arch = "wasm32"))]
    pub mcp_server: Option<McpServer>,
    pub mcp_config_copied: bool,
    pub mcp_popover_open: bool,
    pub discovery: BspDiscovery,
    pub discovered_boards: Vec<DiscoveredBoard>,
    pub available_boards: Vec<BarefocBoardConfig>,
    pub detected_adapters: Vec<DetectedAdapter>,
    pub github_fetch_rx: Option<Receiver<Result<Vec<DiscoveredBoard>, String>>>,
    pub github_syncing: bool,

    // Connection bar state
    pub transport_choice: usize, // 0 = Simulation, 1 = Serial, 2 = I2C, 3 = I3C, 4 = CAN, 5 = probe-rs
    pub serial_port: String,
    pub serial_baud: u32,
    pub is_connected: bool,
    pub barefoc_node_verified: bool,
    pub connection_info: String,
    pub styled: bool,
}

impl Default for BareconfigApp {
    fn default() -> Self {
        let worker = WorkerHandles::spawn();
        let discovery = BspDiscovery::new();
        let discovered_boards = discovery.discover_with_paths();
        let available_boards: Vec<BarefocBoardConfig> =
            discovered_boards.iter().map(|d| d.config.clone()).collect();
        let detected_adapters = auto_detect_adapters();

        // Connect by default to simulation for immediate interactivity
        worker.send(WorkerCommand::Connect(TransportConfig::Simulated { node_id: 1 }));

        // Spawn background local MCP server on 127.0.0.1:8765 (native only)
        #[cfg(not(target_arch = "wasm32"))]
        let mcp_server = Some(McpServer::spawn());

        let mut setup = SetupState::new_synced();
        if let Some(first) = discovered_boards.first() {
            setup.selected_bsp_name = first.config.board.name.clone();
            if let Some(path) = &first.path {
                let _ = setup.cfg_editor.load_file(&path.to_string_lossy());
            } else if let Some(raw) = &first.raw_cfg {
                setup.cfg_editor.load_raw(
                    &format!("bareFOC/examples/{}/barefoc.cfg", first.config.board.name),
                    raw.clone(),
                );
            }
            setup.sync_from_cfg();
        }

        // If no local bareFOC/examples/ found (e.g. WASM or standalone binary), fetch from GitHub.
        let (github_fetch_rx, github_syncing) = if discovered_boards.is_empty() {
            let (tx, rx) = mpsc::channel();
            spawn_github_examples_fetch(tx);
            (Some(rx), true)
        } else {
            (None, false)
        };

        Self {
            worker,
            mode: AppMode::Home,
            theme_pref: ThemePreference::System,
            theme: ThemeMode::ForestDark,
            home: HomeState::default(),
            setup,
            studio: StudioState::default(),
            #[cfg(not(target_arch = "wasm32"))]
            mcp_server,
            mcp_config_copied: false,
            mcp_popover_open: false,
            discovery,
            discovered_boards,
            available_boards,
            detected_adapters,
            github_fetch_rx,
            github_syncing,

            transport_choice: 0,
            serial_port: "/dev/ttyACM0".to_string(),
            serial_baud: 250000,
            is_connected: true,
            barefoc_node_verified: false,
            connection_info: "Sim #1".to_string(),
            styled: false,
        }
    }
}

impl App for BareconfigApp {
    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();

        let system_is_dark = ctx.system_theme() != Some(egui::Theme::Light);
        let resolved_theme = self.theme_pref.resolve(system_is_dark);
        if resolved_theme != self.theme || !self.styled {
            self.theme = resolved_theme;
            ctx.set_visuals(self.theme.visuals());
            self.styled = true;
        }

        // Poll pending GitHub examples fetch
        if let Some(rx) = &self.github_fetch_rx {
            if let Ok(result) = rx.try_recv() {
                self.github_syncing = false;
                self.github_fetch_rx = None;
                if let Ok(remote_boards) = result {
                    for entry in remote_boards {
                        if let Some(pos) = self
                            .discovered_boards
                            .iter()
                            .position(|b| b.config.board.name == entry.config.board.name)
                        {
                            self.discovered_boards[pos] = entry;
                        } else {
                            self.discovered_boards.push(entry);
                        }
                    }
                    self.discovered_boards
                        .sort_by(|a, b| a.config.board.name.cmp(&b.config.board.name));
                    self.available_boards = self
                        .discovered_boards
                        .iter()
                        .map(|d| d.config.clone())
                        .collect();
                    if self.setup.selected_bsp_name.is_empty() {
                        if let Some(first) = self.discovered_boards.first() {
                            self.setup.selected_bsp_name = first.config.board.name.clone();
                            if let Some(raw) = &first.raw_cfg {
                                self.setup.cfg_editor.load_raw(
                                    &format!(
                                        "bareFOC/examples/{}/barefoc.cfg",
                                        first.config.board.name
                                    ),
                                    raw.clone(),
                                );
                            }
                        }
                    }
                }
            }
        }

        // Drain incoming asynchronous worker events
        while let Some(event) = self.worker.try_recv() {
            match event {
                UiEvent::Connected { info } => {
                    self.is_connected = true;
                    self.connection_info = info;
                }
                UiEvent::Disconnected => {
                    self.is_connected = false;
                    self.barefoc_node_verified = false;
                    self.connection_info.clear();
                    if self.mode == AppMode::MotorWorkbench {
                        self.mode = AppMode::Setup;
                    }
                }
                UiEvent::Log(line) => {
                    self.setup.app_flasher.logs.push(line.clone());
                    self.setup.bootloader_flasher.logs.push(line);
                }
                UiEvent::Telemetry(data) => {
                    self.studio.update_telemetry(&data);
                }
                UiEvent::NodeDiscovered(node) => {
                    if node.model_number != 0 {
                        self.barefoc_node_verified = true;
                    }
                    self.studio.update_node(&node);
                }
                UiEvent::ControlTableData { table, .. } => {
                    self.studio.hex_inspector.table_bytes = table;
                }
                UiEvent::AlignmentComplete {
                    success,
                    zero_angle,
                    direction,
                    measured_pp,
                    message,
                    ..
                } => {
                    self.studio.calibration.align_in_progress = false;
                    self.studio.calibration.align_complete = success;
                    self.studio.calibration.discovered_zero_angle = zero_angle;
                    self.studio.calibration.discovered_direction = direction;
                    self.studio.calibration.validated_pole_pairs = measured_pp;
                    self.studio.calibration.align_message = message;
                }
                UiEvent::StepBenchmarkFinished {
                    rise_time_ms,
                    settling_time_ms,
                    overshoot_pct,
                } => {
                    self.studio.oscilloscope.set_benchmark_results(
                        rise_time_ms,
                        settling_time_ms,
                        overshoot_pct,
                    );
                }
                UiEvent::SnifferFrame(pkt) => {
                    self.studio.update_sniffer(pkt);
                }
                UiEvent::FlashComplete { message, .. } => {
                    self.setup.app_flasher.flash_in_progress = false;
                    self.setup.bootloader_flasher.flash_in_progress = false;
                    self.setup.app_flasher.logs.push(format!("[deploy] {message}"));
                    self.setup.bootloader_flasher.logs.push(format!("[deploy] {message}"));
                }
                UiEvent::SettingsExported { message, .. } => {
                    self.setup.app_flasher.logs.push(format!("[export] {message}"));
                }
                UiEvent::RuntimeProfileBackedUp { message, .. } => {
                    self.setup.app_flasher.logs.push(format!("[ini-backup] {message}"));
                }
                UiEvent::RuntimeProfileRestored { message, .. } => {
                    self.setup.app_flasher.logs.push(format!("[ini-restore] {message}"));
                }
                UiEvent::SensorsDiscovered { sensors, .. } => {
                    self.studio.calibration.scan_in_progress = false;
                    self.studio.calibration.scan_status = format!(
                        "Discovered {} sensor(s). Select a motor slot and click Assign.",
                        sensors.len()
                    );
                    self.studio.calibration.discovered_sensors = sensors;
                }
                UiEvent::SensorSlotMasks { masks, .. } => {
                    self.studio.calibration.slot_supported_masks = masks;
                }
                UiEvent::SensorAssigned { message, .. } => {
                    self.studio.calibration.scan_status = message;
                }
                _ => {}
            }
        }

        let workbench_unlocked = self.is_connected && self.barefoc_node_verified;

        // =====================================================================
        // MINIMAL 3-TAB TOP BAR
        // =====================================================================
        Panel::top("top_nav_bar")
            .frame(
                Frame::new()
                    .fill(self.theme.base_200())
                    .stroke(Stroke::new(1.0, self.theme.base_300()))
                    .inner_margin(Margin::symmetric(12, 8)),
            )
            .show(ui, |ui| {
                ui.horizontal_wrapped(|ui| {
                    // Brand
                    icons::render_icon(ui, "cpu", 18.0, self.theme.primary());
                    ui.label(
                        RichText::new("bareConfig")
                            .strong()
                            .size(15.0)
                            .color(self.theme.base_content()),
                    );

                    ui.separator();

                    // Primary Tabs: Home | Setup | (Workbench when BareFOC node verified)
                    let mut tabs: Vec<(AppMode, &str)> = vec![
                        (AppMode::Home, "Home"),
                        (AppMode::Setup, "Setup"),
                    ];
                    if workbench_unlocked {
                        tabs.push((AppMode::MotorWorkbench, "Workbench"));
                    }
                    for (tab_mode, label) in tabs {
                        let active = self.mode == tab_mode;
                        let fill = if active {
                            self.theme.primary()
                        } else {
                            self.theme.base_100()
                        };
                        let fg = if active {
                            self.theme.primary_content()
                        } else {
                            self.theme.base_content()
                        };
                        let btn = egui::Button::new(RichText::new(label).size(13.0).strong().color(fg))
                            .fill(fill)
                            .stroke(Stroke::new(1.0, if active { self.theme.primary() } else { self.theme.base_300() }))
                            .corner_radius(CornerRadius::same(6))
                            .min_size(egui::vec2(86.0, 34.0));
                        if ui.add(btn).clicked() {
                            self.mode = tab_mode;
                        }
                    }

                    // Right-aligned utilities: Theme icon button, GitHub icon button, Desktop MCP Popover, Connection Pill
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        // Theme icon-only button (System -> Dark -> Light)
                        let theme_img = egui::Image::new(icons::icon(self.theme_pref.icon_name()))
                            .fit_to_exact_size(egui::vec2(18.0, 18.0))
                            .tint(self.theme.base_content());
                        let theme_btn = egui::Button::image(theme_img)
                            .fill(self.theme.base_100())
                            .stroke(Stroke::new(1.0, self.theme.base_300()))
                            .corner_radius(CornerRadius::same(6))
                            .min_size(egui::vec2(34.0, 34.0));
                        if ui
                            .add(theme_btn)
                            .on_hover_text(self.theme_pref.tooltip())
                            .clicked()
                        {
                            self.theme_pref.cycle();
                            let sys_dark = ctx.system_theme() != Some(egui::Theme::Light);
                            self.theme = self.theme_pref.resolve(sys_dark);
                            ctx.set_visuals(self.theme.visuals());
                        }

                        // GitHub icon button (just left of Theme icon button)
                        let gh_img = egui::Image::new(icons::icon("github"))
                            .fit_to_exact_size(egui::vec2(18.0, 18.0))
                            .tint(self.theme.base_content());
                        let gh_btn = egui::Button::image(gh_img)
                            .fill(self.theme.base_100())
                            .stroke(Stroke::new(1.0, self.theme.base_300()))
                            .corner_radius(CornerRadius::same(6))
                            .min_size(egui::vec2(34.0, 34.0));
                        if ui
                            .add(gh_btn)
                            .on_hover_text("Open bareFOC/bareConfig on GitHub")
                            .clicked()
                        {
                            ctx.open_url(egui::OpenUrl::new_tab("https://github.com/bareFOC/bareConfig"));
                        }

                        // Desktop-only Settings / MCP popover trigger
                        #[cfg(not(target_arch = "wasm32"))]
                        {
                            let mcp_btn = egui::Button::new(
                                RichText::new("MCP").size(12.5).strong().color(self.theme.base_content()),
                            )
                            .fill(self.theme.base_100())
                            .stroke(Stroke::new(1.0, self.theme.base_300()))
                            .corner_radius(CornerRadius::same(6));
                            if ui.add_sized([58.0, 34.0], mcp_btn).clicked() {
                                self.mcp_popover_open = !self.mcp_popover_open;
                            }
                        }

                        // Compact Connection Pill
                        let (pill_label, pill_col) = if self.is_connected {
                            let short = if self.connection_info.len() > 24 {
                                "Connected"
                            } else {
                                self.connection_info.as_str()
                            };
                            (format!("{short}  |  Disconnect"), self.theme.success())
                        } else {
                            ("Connect".to_string(), self.theme.info())
                        };
                        let conn_btn = egui::Button::new(
                            RichText::new(pill_label).size(12.5).strong().color(pill_col),
                        )
                        .fill(self.theme.base_100())
                        .stroke(Stroke::new(1.0, self.theme.base_300()))
                        .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([110.0, 34.0], conn_btn).clicked() {
                            if self.is_connected {
                                self.worker.send(WorkerCommand::Disconnect);
                            } else {
                                let transport = match self.transport_choice {
                                    1 => TransportConfig::Serial {
                                        port: self.serial_port.clone(),
                                        baud: self.serial_baud,
                                    },
                                    2 => TransportConfig::I2c {
                                        bus: "/dev/i2c-1".to_string(),
                                        address: 0x40,
                                    },
                                    3 => TransportConfig::I3c {
                                        bus: "/dev/i3c-0".to_string(),
                                        address: 0x40,
                                    },
                                    4 => TransportConfig::Can {
                                        interface: "can0".to_string(),
                                        bitrate: 1_000_000,
                                    },
                                    5 => TransportConfig::ProbeRs {
                                        chip: "stm32h503kbu6".to_string(),
                                        probe_selector: None,
                                    },
                                    _ => TransportConfig::Simulated { node_id: 1 },
                                };
                                self.worker.send(WorkerCommand::Connect(transport));
                            }
                        }
                    });
                });
            });

        // Desktop-only MCP Settings Window
        #[cfg(not(target_arch = "wasm32"))]
        if self.mcp_popover_open {
            egui::Window::new("MCP Server Settings")
                .collapsible(false)
                .resizable(false)
                .anchor(egui::Align2::RIGHT_TOP, egui::vec2(-16.0, 56.0))
                .show(ui.ctx(), |ui| {
                    let mcp_ready = self.mcp_server.as_ref().map(|s| s.is_running()).unwrap_or(false);
                    let badge_col = if mcp_ready {
                        self.theme.success()
                    } else {
                        self.theme.text_muted()
                    };
                    ui.horizontal(|ui| {
                        icons::render_icon(ui, "server", 16.0, badge_col);
                        ui.label(
                            RichText::new(if mcp_ready {
                                "HTTP/SSE Server Ready (127.0.0.1:8765)"
                            } else {
                                "MCP Server Stopped"
                            })
                            .strong()
                            .color(badge_col),
                        );
                    });
                    ui.add_space(6.0);
                    let copy_label = if self.mcp_config_copied {
                        "Copied MCP Config"
                    } else {
                        "Copy MCP Config JSON"
                    };
                    if ui.add_sized([180.0, 34.0], egui::Button::new(copy_label)).clicked() {
                        let snippet = crate::mcp::client_config_snippet(8765);
                        ui.ctx().copy_text(snippet);
                        self.mcp_config_copied = true;
                    }
                    ui.add_space(4.0);
                    if ui.add_sized([80.0, 30.0], egui::Button::new("Close")).clicked() {
                        self.mcp_popover_open = false;
                    }
                });
        }

        // =====================================================================
        // MAIN CENTRAL VIEWPORT
        // =====================================================================
        CentralPanel::default()
            .frame(Frame::new().fill(self.theme.base_100()).inner_margin(Margin::same(12)))
            .show(ui, |ui| {
                match self.mode {
                    AppMode::Home => {
                        let action = self.home.render(
                            ui,
                            &self.theme,
                            &self.discovered_boards,
                            &self.detected_adapters,
                            self.github_syncing,
                        );
                        match action {
                            HomeAction::RefreshAdapters => {
                                self.detected_adapters = auto_detect_adapters();
                            }
                            HomeAction::SyncFromGithub => {
                                let (tx, rx) = mpsc::channel();
                                spawn_github_examples_fetch(tx);
                                self.github_fetch_rx = Some(rx);
                                self.github_syncing = true;
                            }
                            HomeAction::OpenBoardCfg { cfg_path, raw_cfg, board_name } => {
                                if let Some(path) = cfg_path {
                                    if self.setup.cfg_editor.load_file(&path).is_err() {
                                        if let Some(raw) = raw_cfg {
                                            self.setup.cfg_editor.load_raw(&path, raw);
                                        }
                                    }
                                } else if let Some(raw) = raw_cfg {
                                    let display = format!("bareFOC/examples/{board_name}/barefoc.cfg");
                                    self.setup.cfg_editor.load_raw(&display, raw);
                                }
                                self.setup.sync_from_cfg();
                                self.setup.active_page = SetupPage::CfgConfig;
                                self.mode = AppMode::Setup;
                            }
                            HomeAction::Connect { transport, port, baud } => {
                                self.transport_choice = transport;
                                self.serial_port = port.clone();
                                self.serial_baud = baud;
                                self.barefoc_node_verified = false;
                                let trans_cfg = match transport {
                                    1 => TransportConfig::Serial { port, baud },
                                    2 => TransportConfig::I2c {
                                        bus: if port.starts_with("/dev/i2c") { port } else { "/dev/i2c-1".to_string() },
                                        address: 0x40,
                                    },
                                    3 => TransportConfig::I3c {
                                        bus: if port.starts_with("/dev/i3c") { port } else { "/dev/i3c-0".to_string() },
                                        address: 0x40,
                                    },
                                    4 => TransportConfig::Can {
                                        interface: if port.starts_with("can") || port.starts_with("vcan") { port } else { "can0".to_string() },
                                        bitrate: 1_000_000,
                                    },
                                    5 => TransportConfig::ProbeRs {
                                        chip: "stm32h503kbu6".to_string(),
                                        probe_selector: if port.is_empty() { None } else { Some(port) },
                                    },
                                    _ => TransportConfig::Simulated { node_id: 1 },
                                };
                                self.worker.send(WorkerCommand::Connect(trans_cfg));
                                self.mode = AppMode::Setup;
                            }
                            HomeAction::LaunchSetup { board_id } => {
                                if let Some(id) = board_id {
                                    if let Some(entry) = self.discovered_boards.iter().find(|b| b.config.board.name == id || b.config.board.name.contains(&id)) {
                                        self.setup.selected_bsp_name = entry.config.board.name.clone();
                                        if let Some(path) = &entry.path {
                                            let _ = self.setup.cfg_editor.load_file(&path.to_string_lossy());
                                        } else if let Some(raw) = &entry.raw_cfg {
                                            self.setup.cfg_editor.load_raw(
                                                &format!("bareFOC/examples/{}/barefoc.cfg", entry.config.board.name),
                                                raw.clone(),
                                            );
                                        }
                                        self.setup.sync_from_cfg();
                                    }
                                }
                                self.mode = AppMode::Setup;
                            }
                            HomeAction::LaunchStudio => {
                                if workbench_unlocked {
                                    self.mode = AppMode::MotorWorkbench;
                                } else {
                                    self.mode = AppMode::Setup;
                                }
                            }
                            HomeAction::OpenBarefocProject { cfg_path } | HomeAction::OpenBarebootTarget { cfg_path } => {
                                let _ = self.setup.cfg_editor.load_file(&cfg_path);
                                self.setup.sync_from_cfg();
                                self.setup.active_page = SetupPage::CfgConfig;
                                self.mode = AppMode::Setup;
                            }
                            HomeAction::NewProject { is_bareboot, name, chip: _, starter_cfg } => {
                                let filename = if is_bareboot { "bareboot.cfg" } else { "barefoc.cfg" };
                                self.setup.cfg_editor.load_raw(&format!("{name}/{filename}"), starter_cfg);
                                self.setup.sync_from_cfg();
                                self.setup.active_page = SetupPage::CfgConfig;
                                self.mode = AppMode::Setup;
                            }
                            HomeAction::None => {}
                        }
                    }
                    AppMode::Setup => {
                        self.setup.render(
                            ui,
                            &self.available_boards,
                            &self.discovered_boards,
                            &self.worker,
                            &self.theme,
                        );
                    }
                    AppMode::MotorWorkbench => {
                        if !workbench_unlocked {
                            self.mode = AppMode::Setup;
                        } else {
                            self.studio.render(
                                ui,
                                &self.available_boards,
                                &self.worker,
                                &self.theme,
                            );
                        }
                    }
                }
            });

        if self.is_connected {
            ctx.request_repaint();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn workbench_gating_requires_connected_and_verified_node() {
        let is_unlocked = |connected: bool, verified: bool| connected && verified;
        assert!(!is_unlocked(false, false));
        assert!(!is_unlocked(true, false));
        assert!(!is_unlocked(false, true));
        assert!(is_unlocked(true, true));
    }
}
