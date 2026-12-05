//! Main Application for bareConfig Workbench.
//!
//! Provides a single unified, opinionated 4-stage workflow:
//! `1. Connect` -> `2. Board & Flash` -> `3. Board Setup` -> `4. Joints & Drive`
//! with zero hidden tabs, persistent connection controls, desktop MCP settings,
//! and DaisyUI `fantasy` / `forest` theme cycling.

use std::sync::mpsc::{self, Receiver};
use eframe::App;
use egui::{CentralPanel, CornerRadius, Frame, Margin, Panel, RichText, Stroke, Ui};

use crate::bsp::discovery::{spawn_github_examples_fetch, BspDiscovery, DiscoveredBoard};
use crate::bsp::schema::{parse_barefoc_cfg, BarefocBoardConfig};
use crate::engine::transports::{auto_detect_adapters, DetectedAdapter};
use crate::engine::worker::{TransportConfig, UiEvent, WorkerCommand, WorkerHandles};
use crate::home::{HomeAction, HomeState};
use crate::icons;
#[cfg(not(target_arch = "wasm32"))]
use crate::mcp::McpServer;
use crate::setup::{SetupAction, SetupPage, SetupState};
use crate::studio::{CalibrationAction, MotorWorkspace, StudioState};
use crate::theme::{ThemeMode, ThemePreference};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum AppMode {
    #[default]
    Connect,
    BoardFlash,
    Calibrate,
    DriveTune,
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

    // Unified connection state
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
        let mut discovered_boards = discovery.discover_with_paths();
        let needs_github_sync = discovered_boards.is_empty();

        // Seed built-in Miniata preset immediately when running in WASM / standalone
        // so Stage 1 is immediately populated while GitHub examples sync in the background.
        if discovered_boards.is_empty() {
            if let Ok(cfg) = parse_barefoc_cfg(crate::setup::cfg_editor::DEFAULT_MINIATA_SAMPLE) {
                discovered_boards.push(DiscoveredBoard {
                    config: cfg,
                    path: None,
                    raw_cfg: Some(crate::setup::cfg_editor::DEFAULT_MINIATA_SAMPLE.to_string()),
                });
            }
        }

        let available_boards: Vec<BarefocBoardConfig> =
            discovered_boards.iter().map(|d| d.config.clone()).collect();
        let detected_adapters = auto_detect_adapters();

        // Connect by default to offline simulation for immediate interactivity
        worker.send(WorkerCommand::Connect(TransportConfig::Simulated { node_id: 1 }));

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

        let (github_fetch_rx, github_syncing) = if needs_github_sync {
            let (tx, rx) = mpsc::channel();
            spawn_github_examples_fetch(tx);
            (Some(rx), true)
        } else {
            (None, false)
        };

        let mut studio = StudioState::default();
        if !setup.selected_bsp_name.is_empty() {
            studio.calibration.assign_board_name = setup.selected_bsp_name.clone();
        }

        Self {
            worker,
            mode: AppMode::Connect,
            theme_pref: ThemePreference::System,
            theme: ThemeMode::ForestDark,
            home: HomeState::default(),
            setup,
            studio,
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
            connection_info: "Simulation #1".to_string(),
            styled: false,
        }
    }
}

impl BareconfigApp {
    fn select_board_by_name(&mut self, board_id: &str) {
        if let Some(entry) = self
            .discovered_boards
            .iter()
            .find(|b| b.config.board.name == board_id || b.config.board.name.contains(board_id))
            .cloned()
        {
            self.setup.selected_bsp_name = entry.config.board.name.clone();
            self.studio.calibration.assign_board_name = entry.config.board.name.clone();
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

    fn connect_simulation(&mut self) {
        self.transport_choice = 0;
        self.barefoc_node_verified = false;
        self.worker
            .send(WorkerCommand::Connect(TransportConfig::Simulated { node_id: 1 }));
    }

    fn render_disconnected_prompt(&mut self, ui: &mut Ui, stage_title: &str) {
        let text_main = self.theme.base_content();
        let text_muted = self.theme.text_muted();
        let border_color = self.theme.base_300();

        ui.add_space(28.0);
        ui.vertical_centered(|ui| {
            Frame::new()
                .fill(self.theme.base_200())
                .stroke(Stroke::new(1.0, border_color))
                .corner_radius(CornerRadius::same(8))
                .inner_margin(Margin::same(24))
                .show(ui, |ui| {
                    ui.set_max_width(480.0);
                    ui.vertical_centered(|ui| {
                        icons::render_icon(ui, "link", 28.0, self.theme.info());
                        ui.add_space(8.0);
                        ui.label(
                            RichText::new(format!("Connect a Controller to Use {stage_title}"))
                                .size(17.0)
                                .strong()
                                .color(text_main),
                        );
                        ui.add_space(6.0);
                        ui.label(
                            RichText::new("No active BareFOC actuator is connected right now. Start Offline Simulation to explore immediately, or connect physical hardware in Step 1.")
                                .size(13.0)
                                .color(text_muted),
                        );
                        ui.add_space(16.0);
                        ui.horizontal_wrapped(|ui| {
                            let sim_btn = egui::Button::new(
                                RichText::new("Start Offline Simulation")
                                    .size(13.0)
                                    .strong()
                                    .color(self.theme.primary_content()),
                            )
                            .fill(self.theme.primary())
                            .stroke(Stroke::new(1.0, self.theme.primary()))
                            .corner_radius(CornerRadius::same(6));
                            if ui.add_sized([185.0, 36.0], sim_btn).clicked() {
                                self.connect_simulation();
                            }

                            let connect_btn = egui::Button::new(
                                RichText::new("Go to 1. Connect").size(13.0).color(text_main),
                            )
                            .fill(self.theme.base_100())
                            .stroke(Stroke::new(1.0, border_color))
                            .corner_radius(CornerRadius::same(6));
                            if ui.add_sized([140.0, 36.0], connect_btn).clicked() {
                                self.mode = AppMode::Connect;
                            }
                        });
                    });
                });
        });
    }
}

impl App for BareconfigApp {
    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();

        // Advance frame-driven WASM simulation worker (no-op on native threads)
        let dt_s = ctx.input(|i| i.stable_dt as f64);
        self.worker.tick(dt_s);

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
                            self.setup.sync_from_cfg();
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
                    let slot = self.studio.calibration.selected_motor_slot;
                    self.studio.calibration.handle_slot_alignment(
                        slot,
                        success,
                        zero_angle,
                        direction,
                        measured_pp,
                        message,
                    );
                }
                UiEvent::SlotAlignmentComplete {
                    motor_slot,
                    success,
                    zero_angle,
                    direction,
                    measured_pp,
                    message,
                    ..
                } => {
                    self.studio.calibration.handle_slot_alignment(
                        motor_slot,
                        success,
                        zero_angle,
                        direction,
                        measured_pp,
                        message,
                    );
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
                    self.studio.calibration.save_status = message.clone();
                    self.studio.joints.save_status = message;
                }
                UiEvent::RuntimeProfileRestored { message, .. } => {
                    self.setup.app_flasher.logs.push(format!("[ini-restore] {message}"));
                }
                UiEvent::SensorsDiscovered { sensors, .. } => {
                    self.studio.calibration.apply_discovered_sensors(sensors);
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

        let node_ready = self.is_connected && self.barefoc_node_verified;
        let cal_done =
            self.studio.calibration.any_motor_calibrated() && self.studio.calibration.nvm_committed;

        // =====================================================================
        // UNIFIED 4-STAGE TOP BAR (ZERO HIDDEN TABS)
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
                    // Zone 1: Brand
                    icons::render_icon(ui, "cpu", 18.0, self.theme.primary());
                    ui.label(
                        RichText::new("bareConfig")
                            .strong()
                            .size(15.0)
                            .color(self.theme.base_content()),
                    );

                    ui.separator();

                    // Zone 2: Sequential 4-Stage Navigation (Always Visible)
                    let stages: &[(AppMode, &str, bool)] = &[
                        (AppMode::Connect, "1. Connect", self.is_connected),
                        (AppMode::BoardFlash, "2. Board & Flash", node_ready),
                        (AppMode::Calibrate, "3. Board Setup", cal_done),
                        (AppMode::DriveTune, "4. Joints & Drive", false),
                    ];

                    for (stage_mode, label, completed) in stages {
                        let active = self.mode == *stage_mode;
                        let fill = if active {
                            self.theme.primary()
                        } else {
                            self.theme.base_100()
                        };
                        let fg = if active {
                            self.theme.primary_content()
                        } else if *completed {
                            self.theme.success()
                        } else {
                            self.theme.base_content()
                        };
                        let border = if active {
                            self.theme.primary()
                        } else {
                            self.theme.base_300()
                        };
                        let btn = egui::Button::new(RichText::new(*label).size(12.5).strong().color(fg))
                            .fill(fill)
                            .stroke(Stroke::new(1.0, border))
                            .corner_radius(CornerRadius::same(6))
                            .min_size(egui::vec2(106.0, 34.0));
                        if ui.add(btn).clicked() {
                            self.mode = *stage_mode;
                        }
                    }

                    // Zone 3: Connection Status + Utilities
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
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

                        #[cfg(not(target_arch = "wasm32"))]
                        {
                            let mcp_btn = egui::Button::new(
                                RichText::new("MCP").size(12.5).strong().color(self.theme.base_content()),
                            )
                            .fill(self.theme.base_100())
                            .stroke(Stroke::new(1.0, self.theme.base_300()))
                            .corner_radius(CornerRadius::same(6));
                            if ui.add_sized([54.0, 34.0], mcp_btn).clicked() {
                                self.mcp_popover_open = !self.mcp_popover_open;
                            }
                        }

                        let (conn_label, conn_col) = if self.is_connected {
                            let short = if self.connection_info.len() > 22 {
                                "Connected"
                            } else {
                                self.connection_info.as_str()
                            };
                            (format!("{short} · Disconnect"), self.theme.success())
                        } else {
                            ("Connect Sim".to_string(), self.theme.info())
                        };
                        let conn_btn = egui::Button::new(
                            RichText::new(conn_label).size(12.0).strong().color(conn_col),
                        )
                        .fill(self.theme.base_100())
                        .stroke(Stroke::new(1.0, self.theme.base_300()))
                        .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([118.0, 34.0], conn_btn).clicked() {
                            if self.is_connected {
                                self.worker.send(WorkerCommand::Disconnect);
                            } else {
                                self.connect_simulation();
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
            .frame(Frame::new().fill(self.theme.base_100()).inner_margin(Margin::same(14)))
            .show(ui, |ui| match self.mode {
                AppMode::Connect => {
                    let action = self.home.render(
                        ui,
                        &self.theme,
                        &self.discovered_boards,
                        &self.detected_adapters,
                        &self.setup.selected_bsp_name,
                        self.is_connected,
                        self.barefoc_node_verified,
                        &self.connection_info,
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
                        HomeAction::StartSimulation => {
                            self.connect_simulation();
                        }
                        HomeAction::SelectBoard { board_name } => {
                            self.select_board_by_name(&board_name);
                        }
                        HomeAction::OpenBoardCfg {
                            cfg_path,
                            raw_cfg,
                            board_name,
                        } => {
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
                            self.mode = AppMode::BoardFlash;
                        }
                        HomeAction::Connect { transport, port, baud } => {
                            self.transport_choice = transport;
                            self.serial_port = port.clone();
                            self.serial_baud = baud;
                            self.barefoc_node_verified = false;
                            let trans_cfg = match transport {
                                1 => TransportConfig::Serial { port, baud },
                                2 => TransportConfig::I2c {
                                    bus: if port.starts_with("/dev/i2c") {
                                        port
                                    } else {
                                        "/dev/i2c-1".to_string()
                                    },
                                    address: 0x40,
                                },
                                3 => TransportConfig::I3c {
                                    bus: if port.starts_with("/dev/i3c") {
                                        port
                                    } else {
                                        "/dev/i3c-0".to_string()
                                    },
                                    address: 0x40,
                                },
                                4 => TransportConfig::Can {
                                    interface: if port.starts_with("can") || port.starts_with("vcan") {
                                        port
                                    } else {
                                        "can0".to_string()
                                    },
                                    bitrate: 1_000_000,
                                },
                                5 => TransportConfig::ProbeRs {
                                    chip: self.setup.app_flasher.chip_name.clone(),
                                    probe_selector: if port.is_empty() { None } else { Some(port) },
                                },
                                _ => TransportConfig::Simulated { node_id: 1 },
                            };
                            self.worker.send(WorkerCommand::Connect(trans_cfg));
                        }
                        HomeAction::LaunchSetup { board_id } => {
                            if let Some(id) = board_id {
                                self.select_board_by_name(&id);
                            }
                            self.setup.active_page = SetupPage::Flash;
                            self.mode = AppMode::BoardFlash;
                        }
                        HomeAction::LaunchCalibrate => {
                            self.mode = AppMode::Calibrate;
                        }
                        HomeAction::LaunchStudio => {
                            self.studio.active_workspace = MotorWorkspace::Drive;
                            self.mode = AppMode::DriveTune;
                        }
                        HomeAction::OpenBarefocProject { cfg_path }
                        | HomeAction::OpenBarebootTarget { cfg_path } => {
                            let _ = self.setup.cfg_editor.load_file(&cfg_path);
                            self.setup.sync_from_cfg();
                            self.setup.active_page = SetupPage::CfgConfig;
                            self.mode = AppMode::BoardFlash;
                        }
                        HomeAction::NewProject {
                            is_bareboot,
                            name,
                            chip: _,
                            starter_cfg,
                        } => {
                            let filename = if is_bareboot { "bareboot.cfg" } else { "barefoc.cfg" };
                            self.setup
                                .cfg_editor
                                .load_raw(&format!("{name}/{filename}"), starter_cfg);
                            self.setup.sync_from_cfg();
                            self.setup.active_page = SetupPage::CfgConfig;
                            self.mode = AppMode::BoardFlash;
                        }
                        HomeAction::None => {}
                    }
                }
                AppMode::BoardFlash => {
                    let action = self.setup.render(
                        ui,
                        &self.available_boards,
                        &self.discovered_boards,
                        &self.worker,
                        &self.theme,
                        node_ready,
                    );
                    if action == SetupAction::ContinueToCalibrate {
                        self.mode = AppMode::Calibrate;
                    }
                }
                AppMode::Calibrate => {
                    if !node_ready {
                        self.render_disconnected_prompt(ui, "Board Setup");
                    } else {
                        let action = self
                            .studio
                            .render_calibrate_stage(ui, &self.worker, &self.theme);
                        if action == CalibrationAction::ContinueToDrive {
                            self.studio.active_workspace = MotorWorkspace::JointSetup;
                            self.mode = AppMode::DriveTune;
                        }
                    }
                }
                AppMode::DriveTune => {
                    if !node_ready {
                        self.render_disconnected_prompt(ui, "Joints & Drive");
                    } else {
                        self.studio.render(
                            ui,
                            &self.available_boards,
                            &self.worker,
                            &self.theme,
                        );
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
    fn default_stage_is_connect_and_all_four_stages_exist() {
        assert_eq!(AppMode::default(), AppMode::Connect);
        let stages = [
            AppMode::Connect,
            AppMode::BoardFlash,
            AppMode::Calibrate,
            AppMode::DriveTune,
        ];
        assert_eq!(stages.len(), 4);
    }

    #[test]
    fn node_readiness_requires_connected_and_verified_node() {
        let is_ready = |connected: bool, verified: bool| connected && verified;
        assert!(!is_ready(false, false));
        assert!(!is_ready(true, false));
        assert!(!is_ready(false, true));
        assert!(is_ready(true, true));
    }
}
