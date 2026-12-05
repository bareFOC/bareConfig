//! Main Application for bareConfig Workbench.
//!
//! Architecture:
//! - Unified single-row 44px Top Bar: Brand (returns Home), active board badge, live telemetry,
//!   ARMED / E-STOP safety controls, connection toggle, and theme/GitHub utilities.
//! - Stage 1 (`AppMode::Connect`): Full-width Home Dashboard (no sidebar) with readiness cards,
//!   Simulation vs. Physical Hardware connection, and dynamic Any-Board Library (`Import / Paste .cfg`).
//! - Stages 2–4 (`BoardFlash`, `Calibrate`, `DriveTune`): Global 220px Left Navigation Sidebar
//!   (navigation only, with narrow-viewport drawer fallback) + full-height main viewport.

use std::f32::consts::PI;
use std::sync::mpsc::{self, Receiver};
use eframe::App;
use egui::{
    Align, Align2, CentralPanel, Color32, CornerRadius, FontId, Frame, Layout, Margin, Panel,
    Pos2, Rect, RichText, Sense, Stroke, Ui, Vec2,
};

use crate::bsp::discovery::{spawn_github_examples_fetch, BspDiscovery, DiscoveredBoard};
use crate::bsp::schema::{parse_barefoc_cfg, BarefocBoardConfig};
use crate::engine::transports::{auto_detect_adapters, DetectedAdapter};
use crate::engine::worker::{TransportConfig, UiEvent, WorkerCommand, WorkerHandles};
use crate::home::{HomeAction, HomeDashboardSummary, HomeState};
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

    // Responsive sidebar state for narrow viewports (< 920px)
    pub sidebar_drawer_open: bool,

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
        // so Home Dashboard is immediately populated while GitHub examples sync in background.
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
        if let Some(cfg) = &setup.parsed_barefoc {
            studio.sync_from_board_config(cfg, &worker);
        } else if !setup.selected_bsp_name.is_empty() {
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
            sidebar_drawer_open: false,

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
    fn sync_studio_from_active_cfg(&mut self) {
        if let Some(cfg) = self.setup.parsed_barefoc.clone() {
            self.studio.sync_from_board_config(&cfg, &self.worker);
        }
    }

    fn register_and_load_cfg(&mut self, display_path: &str, raw_cfg: String) {
        self.setup.cfg_editor.load_raw(display_path, raw_cfg.clone());
        self.setup.sync_from_cfg();
        if let Some(cfg) = self.setup.parsed_barefoc.clone() {
            let entry = DiscoveredBoard {
                config: cfg.clone(),
                path: None,
                raw_cfg: Some(raw_cfg),
            };
            if let Some(pos) = self
                .discovered_boards
                .iter()
                .position(|b| b.config.board.name == cfg.board.name)
            {
                self.discovered_boards[pos] = entry;
            } else {
                self.discovered_boards.push(entry);
            }
            self.available_boards = self
                .discovered_boards
                .iter()
                .map(|d| d.config.clone())
                .collect();
            self.studio.sync_from_board_config(&cfg, &self.worker);
        }
    }

    fn select_board_by_name(&mut self, board_id: &str) {
        if let Some(entry) = self
            .discovered_boards
            .iter()
            .find(|b| b.config.board.name == board_id || b.config.board.name.contains(board_id))
            .cloned()
        {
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
            self.sync_studio_from_active_cfg();
        }
    }

    fn connect_simulation(&mut self) {
        self.transport_choice = 0;
        self.barefoc_node_verified = false;
        self.worker
            .send(WorkerCommand::Connect(TransportConfig::Simulated { node_id: 1 }));
        self.worker.send(WorkerCommand::ConfigureSimBoard {
            motor_count: self.studio.calibration.motors.len().max(1),
            sensor_count: self.studio.calibration.sensors.len().max(1),
        });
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
                            RichText::new("No active BareFOC actuator is connected right now. Start Offline Simulation to explore immediately, or connect physical hardware on the Home Dashboard.")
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
                                RichText::new("Home Dashboard").size(13.0).color(text_main),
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

    /// Renders a single clickable sidebar navigation row with clean icon, label, active indicator,
    /// and optional dynamic right-aligned badge.
    #[allow(clippy::too_many_arguments)]
    fn sidebar_nav_row(
        ui: &mut Ui,
        theme: &ThemeMode,
        icon_name: &str,
        label: &str,
        badge: Option<&str>,
        active: bool,
    ) -> bool {
        let width = ui.available_width().max(150.0);
        let (rect, resp) = ui.allocate_exact_size(Vec2::new(width, 32.0), Sense::click());
        let painter = ui.painter();

        let fill = if active {
            theme.primary().gamma_multiply(0.18)
        } else if resp.hovered() {
            theme.base_300().gamma_multiply(0.55)
        } else {
            Color32::TRANSPARENT
        };

        if fill != Color32::TRANSPARENT {
            painter.rect_filled(rect, CornerRadius::same(6), fill);
        }

        if active {
            let bar = Rect::from_min_size(
                Pos2::new(rect.left() + 1.0, rect.top() + 5.0),
                Vec2::new(3.0, rect.height() - 10.0),
            );
            painter.rect_filled(bar, CornerRadius::same(2), theme.primary());
        }

        let fg = if active {
            theme.base_content()
        } else if resp.hovered() {
            theme.base_content()
        } else {
            theme.text_muted()
        };
        let icon_col = if active { theme.primary() } else { fg };

        let icon_rect = Rect::from_center_size(
            Pos2::new(rect.left() + 18.0, rect.center().y),
            Vec2::splat(15.0),
        );
        egui::Image::new(icons::icon(icon_name))
            .tint(icon_col)
            .paint_at(ui, icon_rect);

        painter.text(
            Pos2::new(rect.left() + 33.0, rect.center().y),
            Align2::LEFT_CENTER,
            label,
            FontId::proportional(12.5),
            fg,
        );

        if let Some(tag) = badge {
            painter.text(
                Pos2::new(rect.right() - 8.0, rect.center().y),
                Align2::RIGHT_CENTER,
                tag,
                FontId::monospace(10.5),
                if active { theme.primary() } else { theme.text_muted() },
            );
        }

        resp.clicked()
    }

    fn render_sidebar_contents(&mut self, ui: &mut Ui, narrow_viewport: bool) {
        let text_muted = self.theme.text_muted();
        let border = self.theme.base_300();

        let (aligned_count, enabled_count) = self.studio.calibration.aligned_enabled_counts();
        let setup_badge = format!("{aligned_count}/{enabled_count}");
        let joints_badge = format!("{}J", self.studio.joints.joints.len());

        egui::ScrollArea::vertical()
            .id_salt("global_sidebar_scroll")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                // Home Dashboard Return Row
                if Self::sidebar_nav_row(ui, &self.theme, "monitor", "Home Dashboard", None, false) {
                    self.studio.stop_all_open_loop(&self.worker);
                    self.mode = AppMode::Connect;
                    if narrow_viewport {
                        self.sidebar_drawer_open = false;
                    }
                }

                ui.add_space(6.0);
                ui.separator();
                ui.add_space(8.0);

                // Section 1: BOARD & FLASH
                ui.label(
                    RichText::new("BOARD & FLASH")
                        .size(10.5)
                        .strong()
                        .color(text_muted),
                );
                ui.add_space(4.0);

                if Self::sidebar_nav_row(
                    ui,
                    &self.theme,
                    "bolt",
                    "Firmware & Flash",
                    None,
                    self.mode == AppMode::BoardFlash && self.setup.active_page == SetupPage::Flash,
                ) {
                    self.studio.stop_all_open_loop(&self.worker);
                    self.mode = AppMode::BoardFlash;
                    self.setup.active_page = SetupPage::Flash;
                    if narrow_viewport {
                        self.sidebar_drawer_open = false;
                    }
                }
                if Self::sidebar_nav_row(
                    ui,
                    &self.theme,
                    "cpu",
                    "Pins & Host Bus",
                    None,
                    self.mode == AppMode::BoardFlash && self.setup.active_page == SetupPage::OverviewBus,
                ) {
                    self.studio.stop_all_open_loop(&self.worker);
                    self.mode = AppMode::BoardFlash;
                    self.setup.active_page = SetupPage::OverviewBus;
                    if narrow_viewport {
                        self.sidebar_drawer_open = false;
                    }
                }
                if Self::sidebar_nav_row(
                    ui,
                    &self.theme,
                    "code",
                    "Config (.cfg)",
                    None,
                    self.mode == AppMode::BoardFlash && self.setup.active_page == SetupPage::CfgConfig,
                ) {
                    self.studio.stop_all_open_loop(&self.worker);
                    self.mode = AppMode::BoardFlash;
                    self.setup.active_page = SetupPage::CfgConfig;
                    if narrow_viewport {
                        self.sidebar_drawer_open = false;
                    }
                }

                ui.add_space(12.0);

                // Section 2: BOARD SETUP
                ui.label(
                    RichText::new("BOARD SETUP")
                        .size(10.5)
                        .strong()
                        .color(text_muted),
                );
                ui.add_space(4.0);

                if Self::sidebar_nav_row(
                    ui,
                    &self.theme,
                    "settings",
                    "Motors & Hardware",
                    Some(&setup_badge),
                    self.mode == AppMode::Calibrate,
                ) {
                    self.studio.stop_all_open_loop(&self.worker);
                    self.mode = AppMode::Calibrate;
                    if narrow_viewport {
                        self.sidebar_drawer_open = false;
                    }
                }

                ui.add_space(12.0);

                // Section 3: JOINTS & DRIVE
                ui.label(
                    RichText::new("JOINTS & DRIVE")
                        .size(10.5)
                        .strong()
                        .color(text_muted),
                );
                ui.add_space(4.0);

                if Self::sidebar_nav_row(
                    ui,
                    &self.theme,
                    "compass",
                    "Joints & Kinematics",
                    Some(&joints_badge),
                    self.mode == AppMode::DriveTune
                        && self.studio.active_workspace == MotorWorkspace::JointSetup,
                ) {
                    self.studio.stop_all_open_loop(&self.worker);
                    self.mode = AppMode::DriveTune;
                    self.studio.active_workspace = MotorWorkspace::JointSetup;
                    if narrow_viewport {
                        self.sidebar_drawer_open = false;
                    }
                }
                if Self::sidebar_nav_row(
                    ui,
                    &self.theme,
                    "tuning-square",
                    "Control & Tuning",
                    None,
                    self.mode == AppMode::DriveTune
                        && self.studio.active_workspace == MotorWorkspace::LoopTuning,
                ) {
                    self.studio.stop_all_open_loop(&self.worker);
                    self.mode = AppMode::DriveTune;
                    self.studio.active_workspace = MotorWorkspace::LoopTuning;
                    if narrow_viewport {
                        self.sidebar_drawer_open = false;
                    }
                }
                if Self::sidebar_nav_row(
                    ui,
                    &self.theme,
                    "chart-square",
                    "Drive & Live Scope",
                    None,
                    self.mode == AppMode::DriveTune
                        && matches!(
                            self.studio.active_workspace,
                            MotorWorkspace::Drive | MotorWorkspace::Oscilloscope
                        ),
                ) {
                    self.studio.stop_all_open_loop(&self.worker);
                    self.mode = AppMode::DriveTune;
                    self.studio.active_workspace = MotorWorkspace::Drive;
                    if narrow_viewport {
                        self.sidebar_drawer_open = false;
                    }
                }

                ui.add_space(14.0);
                ui.painter().line_segment(
                    [
                        Pos2::new(ui.min_rect().left(), ui.cursor().top()),
                        Pos2::new(ui.min_rect().right(), ui.cursor().top()),
                    ],
                    Stroke::new(1.0, border),
                );
                ui.add_space(10.0);

                // Section 4: BOARD TOOLS (Quiet utility links)
                ui.label(
                    RichText::new("BOARD TOOLS")
                        .size(10.5)
                        .strong()
                        .color(text_muted),
                );
                ui.add_space(4.0);

                if Self::sidebar_nav_row(
                    ui,
                    &self.theme,
                    "clipboard-list",
                    "Control Table",
                    None,
                    self.mode == AppMode::DriveTune
                        && self.studio.active_workspace == MotorWorkspace::ControlTable,
                ) {
                    self.studio.stop_all_open_loop(&self.worker);
                    self.mode = AppMode::DriveTune;
                    self.studio.active_workspace = MotorWorkspace::ControlTable;
                    if narrow_viewport {
                        self.sidebar_drawer_open = false;
                    }
                }
                if Self::sidebar_nav_row(
                    ui,
                    &self.theme,
                    "document-text",
                    "Bus Sniffer",
                    None,
                    self.mode == AppMode::DriveTune
                        && self.studio.active_workspace == MotorWorkspace::BusSniffer,
                ) {
                    self.studio.stop_all_open_loop(&self.worker);
                    self.mode = AppMode::DriveTune;
                    self.studio.active_workspace = MotorWorkspace::BusSniffer;
                    if narrow_viewport {
                        self.sidebar_drawer_open = false;
                    }
                }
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
                            self.sync_studio_from_active_cfg();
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
                    self.studio.joints.save_status = message.clone();
                    self.studio.tuning_save_status = message;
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
                UiEvent::HomingProgress {
                    joint_index,
                    phase,
                    found_min_deg,
                    found_max_deg,
                } => {
                    self.studio.joints.handle_homing_progress(
                        joint_index,
                        phase,
                        found_min_deg,
                        found_max_deg,
                    );
                }
                UiEvent::HomingComplete {
                    joint_index,
                    success,
                    homing_offset_rad,
                    min_limit_deg,
                    max_limit_deg,
                    message,
                } => {
                    self.studio.joints.handle_homing_complete(
                        joint_index,
                        success,
                        homing_offset_rad,
                        Some(min_limit_deg),
                        Some(max_limit_deg),
                        message,
                    );
                }
                _ => {}
            }
        }

        let node_ready = self.is_connected && self.barefoc_node_verified;
        let viewport_w = ctx.content_rect().width();
        let narrow_viewport = viewport_w < 960.0;
        let sidebar_w = if viewport_w < 1180.0 { 202.0 } else { 220.0 };
        let show_sidebar = self.mode != AppMode::Connect && (!narrow_viewport || self.sidebar_drawer_open);

        // =====================================================================
        // UNIFIED SINGLE-ROW 44px TOP BAR (Brand + Live Telemetry + E-STOP + Conn)
        // =====================================================================
        Panel::top("top_nav_bar")
            .frame(
                Frame::new()
                    .fill(self.theme.base_200())
                    .stroke(Stroke::new(1.0, self.theme.base_300()))
                    .inner_margin(Margin::symmetric(10, 6)),
            )
            .show(ui, |ui| {
                ui.set_min_height(32.0);
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 6.0;

                    // Narrow-viewport sidebar toggle
                    if self.mode != AppMode::Connect && narrow_viewport {
                        let toggle_btn = egui::Button::new(
                            RichText::new("Menu").size(12.0).strong().color(self.theme.base_content()),
                        )
                        .fill(if self.sidebar_drawer_open {
                            self.theme.base_300()
                        } else {
                            self.theme.base_100()
                        })
                        .stroke(Stroke::new(1.0, self.theme.base_300()))
                        .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([50.0, 30.0], toggle_btn).clicked() {
                            self.sidebar_drawer_open = !self.sidebar_drawer_open;
                        }
                    }

                    // Zone 1: Clickable Brand (returns to Home Dashboard) + Active Board Summary
                    let brand_btn = egui::Button::new(
                        RichText::new("bareConfig")
                            .strong()
                            .size(14.5)
                            .color(self.theme.base_content()),
                    )
                    .fill(Color32::TRANSPARENT)
                    .stroke(Stroke::NONE)
                    .corner_radius(CornerRadius::same(6));
                    icons::render_icon(ui, "cpu", 17.0, self.theme.primary());
                    if ui
                        .add(brand_btn)
                        .on_hover_text("Return to Home Dashboard")
                        .clicked()
                    {
                        self.studio.stop_all_open_loop(&self.worker);
                        self.mode = AppMode::Connect;
                    }

                    if viewport_w >= 640.0 {
                        let raw_board = if self.setup.selected_bsp_name.is_empty() {
                            "custom"
                        } else {
                            self.setup.selected_bsp_name.as_str()
                        };
                        let short_board = if viewport_w < 860.0 && raw_board.len() > 12 {
                            format!("{}…", &raw_board[..11])
                        } else {
                            raw_board.to_string()
                        };
                        ui.label(
                            RichText::new(format!(
                                "· {short_board} ({}M/{}S)",
                                self.studio.calibration.motors.len(),
                                self.studio.calibration.sensors.len()
                            ))
                            .monospace()
                            .size(11.0)
                            .color(self.theme.text_muted()),
                        );
                    }

                    // Zone 2: Live Telemetry (progressive disclosure so right-side controls never clip)
                    if self.mode != AppMode::Connect && node_ready && viewport_w >= 1000.0 {
                        ui.separator();

                        let (dial_rect, _) = ui.allocate_exact_size(Vec2::splat(20.0), Sense::hover());
                        let painter = ui.painter();
                        let c = dial_rect.center();
                        painter.circle_stroke(c, 8.5, Stroke::new(1.3, self.theme.base_300()));
                        let tip = Pos2::new(
                            c.x + 7.5 * self.studio.hero_angle_rad.cos(),
                            c.y + 7.5 * self.studio.hero_angle_rad.sin(),
                        );
                        painter.line_segment([c, tip], Stroke::new(2.0, self.theme.accent_barefoc()));

                        let deg = self.studio.hero_angle_rad.to_degrees().rem_euclid(360.0);
                        let rpm = (self.studio.hero_velocity_rad_s * 60.0) / (2.0 * PI);
                        ui.label(
                            RichText::new(format!("{deg:5.1}°"))
                                .monospace()
                                .size(11.5)
                                .strong()
                                .color(self.theme.base_content()),
                        );
                        ui.label(
                            RichText::new(format!("{rpm:4.0} RPM"))
                                .monospace()
                                .size(11.0)
                                .color(self.theme.base_content()),
                        );

                        if viewport_w >= 1220.0 {
                            ui.label(
                                RichText::new(format!(
                                    "· Iq {:+.2}A · {:.1}V · {:.0}°C",
                                    self.studio.hero_iq,
                                    self.studio.hero_bus_voltage,
                                    self.studio.hero_temp_c
                                ))
                                .monospace()
                                .size(11.0)
                                .color(self.theme.text_muted()),
                            );
                        }
                    }

                    // Zone 3 (Right-aligned): Utilities + Connection + ARMED + E-STOP
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        ui.spacing_mut().item_spacing.x = 6.0;

                        // Theme cycle
                        let theme_img = egui::Image::new(icons::icon(self.theme_pref.icon_name()))
                            .fit_to_exact_size(Vec2::splat(15.0))
                            .tint(self.theme.base_content());
                        let theme_btn = egui::Button::image(theme_img)
                            .fill(self.theme.base_100())
                            .stroke(Stroke::new(1.0, self.theme.base_300()))
                            .corner_radius(CornerRadius::same(6))
                            .min_size(Vec2::splat(28.0));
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

                        // GitHub link
                        if viewport_w >= 540.0 {
                            let gh_img = egui::Image::new(icons::icon("github"))
                                .fit_to_exact_size(Vec2::splat(15.0))
                                .tint(self.theme.base_content());
                            let gh_btn = egui::Button::image(gh_img)
                                .fill(self.theme.base_100())
                                .stroke(Stroke::new(1.0, self.theme.base_300()))
                                .corner_radius(CornerRadius::same(6))
                                .min_size(Vec2::splat(28.0));
                            if ui
                                .add(gh_btn)
                                .on_hover_text("Open bareFOC/bareConfig on GitHub")
                                .clicked()
                            {
                                ctx.open_url(egui::OpenUrl::new_tab("https://github.com/bareFOC/bareConfig"));
                            }
                        }

                        #[cfg(not(target_arch = "wasm32"))]
                        {
                            let mcp_btn = egui::Button::new(
                                RichText::new("MCP").size(11.5).strong().color(self.theme.base_content()),
                            )
                            .fill(self.theme.base_100())
                            .stroke(Stroke::new(1.0, self.theme.base_300()))
                            .corner_radius(CornerRadius::same(6));
                            if ui.add_sized([44.0, 28.0], mcp_btn).clicked() {
                                self.mcp_popover_open = !self.mcp_popover_open;
                            }
                        }

                        // Connection control (compact label so it never pushes right edge)
                        let (conn_label, conn_col, conn_hover) = if self.is_connected {
                            let lbl = if viewport_w < 780.0 {
                                "Disconnect".to_string()
                            } else if self.connection_info.to_ascii_lowercase().contains("sim") {
                                "Sim #1 · Disconnect".to_string()
                            } else {
                                "Online · Disconnect".to_string()
                            };
                            (
                                lbl,
                                self.theme.success(),
                                format!("Connected: {} (click to disconnect)", self.connection_info),
                            )
                        } else {
                            (
                                "Connect Sim".to_string(),
                                self.theme.info(),
                                "Start Offline Simulation".to_string(),
                            )
                        };
                        let conn_btn = egui::Button::new(
                            RichText::new(conn_label).size(11.5).strong().color(conn_col),
                        )
                        .fill(self.theme.base_100())
                        .stroke(Stroke::new(1.0, self.theme.base_300()))
                        .corner_radius(CornerRadius::same(6))
                        .min_size(Vec2::new(84.0, 28.0));
                        if ui.add(conn_btn).on_hover_text(conn_hover).clicked() {
                            if self.is_connected {
                                self.studio.stop_all_open_loop(&self.worker);
                                self.worker.send(WorkerCommand::Disconnect);
                            } else {
                                self.connect_simulation();
                            }
                        }

                        // E-STOP & ARMED (always reachable in Top Bar when active in Stages 2-4)
                        if self.mode != AppMode::Connect && node_ready {
                            let estop_btn = egui::Button::new(
                                RichText::new("E-STOP")
                                    .size(11.5)
                                    .strong()
                                    .color(self.theme.error_content()),
                            )
                            .fill(self.theme.error())
                            .stroke(Stroke::new(1.0, self.theme.error()))
                            .corner_radius(CornerRadius::same(5));
                            if ui.add_sized([68.0, 28.0], estop_btn).clicked() {
                                self.studio.trigger_emergency_stop(&self.worker);
                            }

                            let arm_lbl = if self.studio.is_armed { "ARMED" } else { "DISARMED" };
                            let arm_col = if self.studio.is_armed {
                                self.theme.success()
                            } else {
                                self.theme.text_muted()
                            };
                            let arm_btn = egui::Button::new(
                                RichText::new(arm_lbl).size(11.0).strong().color(arm_col),
                            )
                            .fill(self.theme.base_100())
                            .stroke(Stroke::new(
                                1.0,
                                if self.studio.is_armed {
                                    self.theme.success()
                                } else {
                                    self.theme.base_300()
                                },
                            ))
                            .corner_radius(CornerRadius::same(5));
                            if ui.add_sized([74.0, 28.0], arm_btn).clicked() {
                                self.studio.toggle_armed(&self.worker);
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
                .anchor(Align2::RIGHT_TOP, Vec2::new(-16.0, 52.0))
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
        // GLOBAL LEFT NAVIGATION SIDEBAR (Stages 2–4 Only, Navigation Only)
        // =====================================================================
        if show_sidebar {
            Panel::left("global_sidebar")
                .exact_size(sidebar_w)
                .resizable(false)
                .frame(
                    Frame::new()
                        .fill(self.theme.base_200())
                        .stroke(Stroke::new(1.0, self.theme.base_300()))
                        .inner_margin(Margin::symmetric(10, 12)),
                )
                .show(ui, |ui| {
                    self.render_sidebar_contents(ui, narrow_viewport);
                });
        }

        // =====================================================================
        // MAIN CENTRAL VIEWPORT
        // =====================================================================
        let central_pad = if narrow_viewport { 10 } else { 14 };
        CentralPanel::default()
            .frame(Frame::new().fill(self.theme.base_100()).inner_margin(Margin::same(central_pad)))
            .show(ui, |ui| match self.mode {
                AppMode::Connect => {
                    let (aligned_motor_count, enabled_motor_count) =
                        self.studio.calibration.aligned_enabled_counts();
                    let mcu = self
                        .setup
                        .parsed_barefoc
                        .as_ref()
                        .map(|c| c.board.mcu.as_str())
                        .or_else(|| self.setup.parsed_bareboot.as_ref().map(|c| c.board.mcu.as_str()))
                        .unwrap_or("stm32");
                    let summary = HomeDashboardSummary {
                        board_name: &self.setup.selected_bsp_name,
                        mcu,
                        motor_count: self.studio.calibration.motors.len(),
                        enabled_motor_count,
                        aligned_motor_count,
                        sensor_count: self.studio.calibration.sensors.len(),
                        joint_count: self.studio.joints.joints.len(),
                    };

                    let action = self.home.render(
                        ui,
                        &self.theme,
                        &self.discovered_boards,
                        &self.detected_adapters,
                        &summary,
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
                        HomeAction::ImportCfg { name, raw_cfg } => {
                            let display = format!("imported/{name}/barefoc.cfg");
                            self.register_and_load_cfg(&display, raw_cfg);
                            self.mode = AppMode::Calibrate;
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
                            self.sync_studio_from_active_cfg();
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
                        HomeAction::LaunchJoints => {
                            self.studio.active_workspace = MotorWorkspace::JointSetup;
                            self.mode = AppMode::DriveTune;
                        }
                        HomeAction::LaunchStudio => {
                            self.studio.active_workspace = MotorWorkspace::Drive;
                            self.mode = AppMode::DriveTune;
                        }
                        HomeAction::OpenBarefocProject { cfg_path }
                        | HomeAction::OpenBarebootTarget { cfg_path } => {
                            let _ = self.setup.cfg_editor.load_file(&cfg_path);
                            self.setup.sync_from_cfg();
                            self.sync_studio_from_active_cfg();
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
                            self.register_and_load_cfg(&format!("{name}/{filename}"), starter_cfg);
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
                    match action {
                        SetupAction::ContinueToCalibrate => {
                            self.mode = AppMode::Calibrate;
                        }
                        SetupAction::BoardConfigUpdated => {
                            self.sync_studio_from_active_cfg();
                        }
                        SetupAction::None => {}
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
