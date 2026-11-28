//! Main Application for bareConfig Workbench.
//!
//! Provides dynamic top tab navigation ("BareFOC Setup" / "BareBOOT Setup" and
//! conditionally-gated "Motor Workbench"), universal hero telemetry header,
//! MCP server integration with 1-click config copying, and theme management with zero emojis.

use std::sync::mpsc::{self, Receiver};
use eframe::App;
use egui::{CentralPanel, Color32, CornerRadius, Frame, Margin, Panel, RichText, Stroke, Ui};

use crate::bsp::discovery::{spawn_github_examples_fetch, BspDiscovery, DiscoveredBoard};
use crate::bsp::schema::BarefocBoardConfig;
use crate::engine::transports::{auto_detect_adapters, DetectedAdapter};
use crate::engine::worker::{TransportConfig, UiEvent, WorkerCommand, WorkerHandles};
use crate::home::{ExperienceMode, HomeAction, HomeState, WorkspaceMode};
use crate::icons;
use crate::mcp::McpServer;
use crate::setup::{SetupPage, SetupState};
use crate::studio::StudioState;
use crate::theme::ThemeMode;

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
    pub experience: ExperienceMode,
    pub theme: ThemeMode,
    pub home: HomeState,
    pub setup: SetupState,
    pub studio: StudioState,
    pub mcp_server: Option<McpServer>,
    pub mcp_config_copied: bool,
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
    pub connection_info: String,
    pub status_message: String,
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
        #[cfg(target_arch = "wasm32")]
        let mcp_server = None;

        let mut setup = SetupState::default();
        if let Some(first) = discovered_boards.first() {
            setup.selected_bsp_name = first.config.board.name.clone();
            if let Some(path) = &first.path {
                let _ = setup.toml_editor.load_file(&path.to_string_lossy());
            } else if let Some(raw) = &first.raw_toml {
                setup.toml_editor.load_raw(
                    &format!("bareFOC/examples/{}/barefoc.toml", first.config.board.name),
                    raw.clone(),
                );
            }
        }

        // If no local bareFOC/examples/ found (e.g. WASM or standalone binary), fetch from GitHub.
        let (github_fetch_rx, github_syncing, status_message) = if discovered_boards.is_empty() {
            let (tx, rx) = mpsc::channel();
            spawn_github_examples_fetch(tx);
            (Some(rx), true, "Fetching boards from GitHub bareFOC/examples...".to_string())
        } else {
            (None, false, "Ready".to_string())
        };

        Self {
            worker,
            mode: AppMode::Home,
            experience: ExperienceMode::Beginner,
            theme: ThemeMode::BlackDark,
            home: HomeState::default(),
            setup,
            studio: StudioState::default(),
            mcp_server,
            mcp_config_copied: false,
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
            connection_info: "Simulation: Virtual Actuator #1".to_string(),
            status_message,
            styled: false,
        }
    }
}

impl App for BareconfigApp {
    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();

        // Apply theme visuals once on startup or when requested
        if !self.styled {
            ctx.set_visuals(self.theme.visuals());
            self.styled = true;
        }

        // Poll pending GitHub examples fetch
        if let Some(rx) = &self.github_fetch_rx {
            if let Ok(result) = rx.try_recv() {
                self.github_syncing = false;
                self.github_fetch_rx = None;
                match result {
                    Ok(remote_boards) => {
                        let count = remote_boards.len();
                        for entry in remote_boards {
                            if let Some(pos) = self.discovered_boards.iter().position(|b| b.config.board.name == entry.config.board.name) {
                                self.discovered_boards[pos] = entry;
                            } else {
                                self.discovered_boards.push(entry);
                            }
                        }
                        self.discovered_boards.sort_by(|a, b| a.config.board.name.cmp(&b.config.board.name));
                        self.available_boards = self.discovered_boards.iter().map(|d| d.config.clone()).collect();
                        if self.setup.selected_bsp_name.is_empty() {
                            if let Some(first) = self.discovered_boards.first() {
                                self.setup.selected_bsp_name = first.config.board.name.clone();
                                if let Some(raw) = &first.raw_toml {
                                    self.setup.toml_editor.load_raw(
                                        &format!("bareFOC/examples/{}/barefoc.toml", first.config.board.name),
                                        raw.clone(),
                                    );
                                }
                            }
                        }
                        self.status_message = format!("Synced {count} board(s) from GitHub bareFOC/examples");
                    }
                    Err(err) => {
                        self.status_message = format!("GitHub sync failed: {err}");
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
                    self.connection_info.clear();
                    // Conditional fallback: if disconnected, leave Motor Workbench
                    if self.mode == AppMode::MotorWorkbench {
                        self.mode = AppMode::Setup;
                    }
                }
                UiEvent::Status(msg) => {
                    self.status_message = msg;
                }
                UiEvent::Log(line) => {
                    self.setup.app_flasher.logs.push(line.clone());
                    self.setup.bootloader_flasher.logs.push(line);
                }
                UiEvent::Telemetry(data) => {
                    self.studio.update_telemetry(&data);
                }
                UiEvent::NodeDiscovered(node) => {
                    self.studio.update_node(&node);
                }
                UiEvent::ControlTableData { table, .. } => {
                    self.studio.hex_inspector.table_bytes = table;
                }
                UiEvent::AlignmentComplete { success, zero_angle, direction, measured_pp, message, .. } => {
                    self.studio.calibration.align_in_progress = false;
                    self.studio.calibration.align_complete = success;
                    self.studio.calibration.discovered_zero_angle = zero_angle;
                    self.studio.calibration.discovered_direction = direction;
                    self.studio.calibration.validated_pole_pairs = measured_pp;
                    self.studio.calibration.align_message = message;
                }
                UiEvent::StepBenchmarkFinished { rise_time_ms, settling_time_ms, overshoot_pct } => {
                    self.studio.oscilloscope.set_benchmark_results(rise_time_ms, settling_time_ms, overshoot_pct);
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
                UiEvent::BringupComplete { message, .. } => {
                    self.status_message = message;
                }
                UiEvent::SettingsExported { path, message } => {
                    self.setup.app_flasher.logs.push(format!("[export] {message}"));
                    self.status_message = format!("Exported settings to {path}");
                }
                _ => {}
            }
        }

        let is_barefoc = self.home.mode == WorkspaceMode::BarefocMotor;

        // =====================================================================
        // TOP NAVIGATION BAR
        // =====================================================================
        Panel::top("top_nav_bar").show(ui, |ui| {
            ui.add_space(2.0);
            ui.horizontal(|ui| {
                // Return to Home Hub button
                let home_active = self.mode == AppMode::Home;
                let home_btn = egui::Button::new(
                    RichText::new(" < Home Hub ")
                        .size(12.0)
                        .strong()
                        .color(if home_active { Color32::WHITE } else { self.theme.text_muted() }),
                )
                .fill(if home_active { self.theme.primary() } else { self.theme.bg_surface() })
                .stroke(Stroke::new(1.0, self.theme.border()))
                .corner_radius(CornerRadius::same(6));

                if ui.add(home_btn).clicked() {
                    self.mode = AppMode::Home;
                }

                ui.separator();

                // Brand Title
                ui.label(
                    RichText::new("bareConfig")
                        .strong()
                        .size(15.0)
                        .color(self.theme.accent_barefoc()),
                );

                ui.separator();

                // Setup Tab Name ("BareFOC Setup" vs "BareBOOT Setup")
                let setup_tab_name = if is_barefoc { "BareFOC Setup" } else { "BareBOOT Setup" };
                if ui.selectable_label(self.mode == AppMode::Setup, setup_tab_name).clicked() {
                    self.mode = AppMode::Setup;
                }

                // Motor Workbench Tab: Visible ONLY when connected && in BareFOC mode
                if self.is_connected && is_barefoc {
                    if ui.selectable_label(self.mode == AppMode::MotorWorkbench, "Motor Workbench").clicked() {
                        self.mode = AppMode::MotorWorkbench;
                    }
                }

                ui.separator();

                // Experience Mode Toggle (Beginner vs Advanced)
                let (exp_label, exp_fill) = match self.experience {
                    ExperienceMode::Beginner => ("Mode: Beginner", self.theme.bg_surface()),
                    ExperienceMode::Advanced => ("Mode: Advanced", self.theme.primary()),
                };
                let exp_text_col = match self.experience {
                    ExperienceMode::Beginner => self.theme.text_primary(),
                    ExperienceMode::Advanced => Color32::WHITE,
                };
                let exp_btn = egui::Button::new(
                    RichText::new(exp_label).size(11.0).strong().color(exp_text_col),
                )
                .fill(exp_fill)
                .stroke(Stroke::new(1.0, self.theme.border()))
                .corner_radius(CornerRadius::same(6));
                if ui.add(exp_btn).clicked() {
                    self.experience = match self.experience {
                        ExperienceMode::Beginner => ExperienceMode::Advanced,
                        ExperienceMode::Advanced => ExperienceMode::Beginner,
                    };
                }

                ui.separator();

                // Theme switcher toggle button
                let (theme_icon, theme_label) = match self.theme {
                    ThemeMode::LofiLight => ("moon", "Dark"),
                    ThemeMode::BlackDark => ("sun", "Light"),
                };
                let theme_btn = egui::Button::new(
                    RichText::new(format!(" {theme_label} "))
                        .size(11.0)
                        .strong()
                        .color(self.theme.text_primary()),
                )
                .fill(self.theme.bg_surface())
                .stroke(Stroke::new(1.0, self.theme.border()))
                .corner_radius(CornerRadius::same(6));

                ui.horizontal(|ui| {
                    icons::render_icon(ui, theme_icon, 14.0, self.theme.text_primary());
                    if ui.add(theme_btn).clicked() {
                        self.theme.toggle();
                        ctx.set_visuals(self.theme.visuals());
                    }
                });

                ui.separator();

                // In-App MCP Server Status Badge & 1-Click "Copy MCP Config"
                let mcp_ready = self.mcp_server.as_ref().map(|s| s.is_running()).unwrap_or(false);
                let mcp_badge_color = if mcp_ready { self.theme.success() } else { self.theme.text_muted() };
                ui.horizontal(|ui| {
                    icons::render_icon(ui, "server", 14.0, mcp_badge_color);
                    ui.label(
                        RichText::new("MCP: 8765 Ready")
                            .size(11.0)
                            .strong()
                            .color(mcp_badge_color),
                    );

                    let copy_btn_text = if self.mcp_config_copied { "Copied!" } else { "Copy MCP Config" };
                    let copy_btn = egui::Button::new(
                        RichText::new(copy_btn_text).size(11.0).color(self.theme.text_primary()),
                    )
                    .fill(self.theme.bg_surface())
                    .stroke(Stroke::new(1.0, self.theme.border()))
                    .corner_radius(CornerRadius::same(6));

                    icons::render_icon(ui, "copy", 14.0, self.theme.text_muted());
                    if ui.add(copy_btn).clicked() {
                        let snippet = crate::mcp::client_config_snippet(8765);
                        ui.ctx().copy_text(snippet);
                        self.mcp_config_copied = true;
                    }
                });

                ui.separator();

                // Hardware Connection status / controls
                ui.label(RichText::new("Bus:").size(11.0).color(self.theme.text_muted()));
                egui::ComboBox::from_id_salt("top_transport_select")
                    .selected_text(match self.transport_choice {
                        0 => "Simulation",
                        1 => "UART Serial",
                        2 => "I2C Bus",
                        3 => "I3C Bus",
                        4 => "CAN Bus",
                        5 => "probe-rs SWD",
                        _ => "Unknown",
                    })
                    .show_ui(ui, |ui| {
                        ui.selectable_value(&mut self.transport_choice, 0, "Simulation");
                        ui.selectable_value(&mut self.transport_choice, 1, "UART Serial");
                        ui.selectable_value(&mut self.transport_choice, 2, "I2C Bus");
                        ui.selectable_value(&mut self.transport_choice, 3, "I3C Bus");
                        ui.selectable_value(&mut self.transport_choice, 4, "CAN Bus");
                        ui.selectable_value(&mut self.transport_choice, 5, "probe-rs SWD");
                    });

                if self.is_connected {
                    if ui.button(RichText::new("Disconnect").size(11.0).color(self.theme.error())).clicked() {
                        self.worker.send(WorkerCommand::Disconnect);
                    }
                    ui.label(RichText::new(&self.connection_info).size(11.0).color(self.theme.success()));
                } else {
                    if ui.button(RichText::new("Connect").size(11.0).color(self.theme.accent_barefoc())).clicked() {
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

                // Status message aligned to right
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.label(RichText::new(&self.status_message).size(11.0).color(self.theme.text_muted()));
                });
            });
            ui.add_space(2.0);
        });

        // =====================================================================
        // MAIN CENTRAL VIEWPORT
        // =====================================================================
        CentralPanel::default()
            .frame(Frame::new().fill(self.theme.bg_base()).inner_margin(Margin::same(12)))
            .show(ui, |ui| {
                match self.mode {
                    AppMode::Home => {
                        let action = self.home.render(
                            ui,
                            &self.theme,
                            self.experience,
                            &self.discovered_boards,
                            &self.detected_adapters,
                            self.github_syncing,
                        );
                        match action {
                            HomeAction::RefreshAdapters => {
                                self.detected_adapters = auto_detect_adapters();
                                self.status_message = format!("Detected {} adapter(s)/probe(s)", self.detected_adapters.len());
                            }
                            HomeAction::SyncFromGithub => {
                                let (tx, rx) = mpsc::channel();
                                spawn_github_examples_fetch(tx);
                                self.github_fetch_rx = Some(rx);
                                self.github_syncing = true;
                                self.status_message = "Syncing boards from GitHub bareFOC/examples...".to_string();
                            }
                            HomeAction::OpenBoardToml { toml_path, raw_toml, board_name } => {
                                if let Some(path) = toml_path {
                                    if let Err(err) = self.setup.toml_editor.load_file(&path) {
                                        if let Some(raw) = raw_toml {
                                            self.setup.toml_editor.load_raw(&path, raw);
                                            self.status_message = format!("Loaded {board_name} from cache");
                                        } else {
                                            self.status_message = err;
                                        }
                                    } else {
                                        self.status_message = format!("Loaded {path}");
                                    }
                                } else if let Some(raw) = raw_toml {
                                    let display = format!("bareFOC/examples/{board_name}/barefoc.toml");
                                    self.setup.toml_editor.load_raw(&display, raw);
                                    self.status_message = format!("Loaded {board_name} from GitHub");
                                }
                                self.setup.active_page = SetupPage::TomlConfig;
                                self.mode = AppMode::Setup;
                            }
                            HomeAction::Connect { transport, port, baud } => {
                                self.transport_choice = transport;
                                self.serial_port = port.clone();
                                self.serial_baud = baud;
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
                                if self.home.mode == WorkspaceMode::BarefocMotor {
                                    self.mode = AppMode::MotorWorkbench;
                                } else {
                                    self.mode = AppMode::Setup;
                                }
                            }
                            HomeAction::LaunchSetup { board_id, step } => {
                                if let Some(id) = board_id {
                                    if let Some(entry) = self.discovered_boards.iter().find(|b| b.config.board.name == id || b.config.board.name.contains(&id)) {
                                        self.setup.selected_bsp_name = entry.config.board.name.clone();
                                        if let Some(path) = &entry.path {
                                            let _ = self.setup.toml_editor.load_file(&path.to_string_lossy());
                                        } else if let Some(raw) = &entry.raw_toml {
                                            self.setup.toml_editor.load_raw(
                                                &format!("bareFOC/examples/{}/barefoc.toml", entry.config.board.name),
                                                raw.clone(),
                                            );
                                        }
                                    }
                                }
                                if let Some(s) = step {
                                    self.setup.guided_step = s;
                                }
                                if self.setup.active_page == SetupPage::TomlConfig && self.experience == ExperienceMode::Beginner {
                                    self.setup.active_page = SetupPage::BoardPins;
                                }
                                self.mode = AppMode::Setup;
                            }
                            HomeAction::LaunchStudio => {
                                if self.is_connected && is_barefoc {
                                    self.mode = AppMode::MotorWorkbench;
                                } else {
                                    self.mode = AppMode::Setup;
                                }
                            }
                            HomeAction::OpenBarefocProject { toml_path } => {
                                if let Err(err) = self.setup.toml_editor.load_file(&toml_path) {
                                    self.status_message = err;
                                } else {
                                    self.status_message = format!("Loaded {toml_path}");
                                }
                                self.setup.active_page = SetupPage::TomlConfig;
                                self.mode = AppMode::Setup;
                            }
                            HomeAction::OpenBarebootTarget { toml_path } => {
                                if let Err(err) = self.setup.toml_editor.load_file(&toml_path) {
                                    self.status_message = err;
                                } else {
                                    self.status_message = format!("Loaded {toml_path}");
                                }
                                self.setup.active_page = SetupPage::TomlConfig;
                                self.mode = AppMode::Setup;
                            }
                            HomeAction::NewProject { is_bareboot, name, chip } => {
                                if is_bareboot {
                                    self.status_message = format!("Created new BareBoot target: {name} ({chip})");
                                } else {
                                    self.status_message = format!("Created new BareFOC motor project: {name} ({chip})");
                                }
                                self.setup.active_page = SetupPage::TomlConfig;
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
                            &self.detected_adapters,
                            &self.worker,
                            &self.theme,
                            self.home.mode == WorkspaceMode::BarebootBootloader,
                            self.experience,
                            self.studio.hero_angle_rad,
                            self.is_connected,
                            self.studio.calibration.align_complete,
                            &self.studio.calibration.align_message,
                        );
                    }
                    AppMode::MotorWorkbench => {
                        if !self.is_connected || !is_barefoc {
                            self.mode = AppMode::Setup;
                        } else {
                            self.studio.render(
                                ui,
                                &self.available_boards,
                                &self.worker,
                                &self.theme,
                                self.experience,
                            );
                        }
                    }
                }
            });

        // Continuous repaint when connected for 60 FPS oscilloscope & dial streaming
        if self.is_connected {
            ctx.request_repaint();
        }
    }
}
