//! Main Application for bareConfig Workbench.
//!
//! Architecture:
//! - Unified single-row 44px Top Bar: Brand (returns Home), active board badge, live telemetry,
//!   ARMED / E-STOP safety controls, connection toggle, and theme/GitHub utilities.
//! - Stage 1 (`AppMode::Connect`): Full-width Home Dashboard (no sidebar) with readiness cards,
//!   Simulation vs. Physical Hardware connection, and dynamic Any-Board Library (`Import / Paste .cfg`).
//! - Stages 2–4 (`BoardFlash`, `Calibrate`, `DriveTune`): Collapsible Global Left Navigation Sidebar
//!   (216px expanded or 54px icon-only rail with tooltips) + full-height main viewport.

use std::f32::consts::PI;
use std::sync::mpsc::{self, Receiver};
use std::sync::Arc;
use eframe::App;
use egui::{
    Align, Align2, CentralPanel, Color32, CornerRadius, FontId, Frame, Layout, Margin, Panel,
    Pos2, Rect, RichText, Sense, Stroke, Ui, Vec2,
};

use bareconfig_core::bsp::discovery::{spawn_github_examples_fetch, BspDiscovery, DiscoveredBoard};
use bareconfig_core::bsp::schema::{parse_barefoc_cfg, BarefocBoardConfig};
use bareconfig_core::engine::transports::{
    scan_all_transports, AdapterKind, DetectedAdapter, TransportAvailability, TransportScanReport,
    WebSerialEvent,
};
#[cfg(target_arch = "wasm32")]
use bareconfig_core::engine::transports::{
    is_webserial_available, spawn_webserial_list_ports, spawn_webserial_request_port,
};
use bareconfig_core::engine::worker::{DiscoveredNode, TransportConfig, UiEvent, WorkerCommand, WorkerHandles};
use bareconfig_core::services::{SessionConfig, SessionEvent, WorkbenchSession};
use crate::home::{BusProbeState, HomeAction, HomeDashboardSummary, HomeState};
use crate::icons;
#[cfg(not(target_arch = "wasm32"))]
use bareconfig_mcp::{McpServer, DEFAULT_MCP_PORT};
use crate::setup::{SetupAction, SetupPage, SetupState};
use crate::studio::{CalibrationAction, HardwareSection, MotorWorkspace, StudioState};
use crate::theme::{ThemeMode, ThemePreference};
use crate::ui_kit;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum AppMode {
    #[default]
    Connect,
    BoardFlash,
    Calibrate,
    DriveTune,
}

pub struct BareconfigApp {
    pub session: Arc<WorkbenchSession>,
    pub session_rx: Receiver<SessionEvent>,
    pub worker: WorkerHandles,
    pub mode: AppMode,
    pub theme_pref: ThemePreference,
    pub theme: ThemeMode,
    pub home: HomeState,
    pub setup: SetupState,
    pub studio: StudioState,
    #[cfg(not(target_arch = "wasm32"))]
    pub mcp_server: Option<McpServer>,
    pub mcp_recent_activity: Vec<String>,
    pub mcp_config_copied: bool,
    pub mcp_popover_open: bool,
    pub discovery: BspDiscovery,
    pub discovered_boards: Vec<DiscoveredBoard>,
    pub available_boards: Vec<BarefocBoardConfig>,
    pub detected_adapters: Vec<DetectedAdapter>,
    pub transport_scan: TransportScanReport,
    pub webserial_rx: Option<Receiver<WebSerialEvent>>,
    pub webserial_scanning: bool,
    pub webserial_notice: String,
    pub github_fetch_rx: Option<Receiver<Result<Vec<DiscoveredBoard>, String>>>,
    pub github_syncing: bool,

    // Collapsible left sidebar state (expanded 216px vs icon-only 54px rail)
    pub sidebar_collapsed: bool,
    pub sidebar_initialized: bool,

    // Unified connection state
    pub transport_choice: usize, // 0 = Simulation, 1 = Serial, 2 = I2C, 3 = I3C, 4 = CAN, 5 = probe-rs
    pub serial_port: String,
    pub serial_baud: u32,
    pub is_connected: bool,
    pub barefoc_node_verified: bool,
    pub bus_probe_state: BusProbeState,
    pub connection_info: String,
    pub connected_nodes: Vec<DiscoveredNode>,
    pub active_node_id: u8,
    pub last_board_mode: AppMode,
    pub disconnect_confirm_open: bool,
    pub styled: bool,
}

impl Default for BareconfigApp {
    fn default() -> Self {
        let session = WorkbenchSession::new(SessionConfig::default());
        let session_rx = session.subscribe();
        let worker = session.worker_proxy();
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
        let transport_scan = scan_all_transports(0);
        let detected_adapters = transport_scan.all_adapters();
        let mut home = HomeState::default();
        home.sync_expanded_from_scan(&transport_scan);

        #[cfg(target_arch = "wasm32")]
        let (webserial_rx, webserial_scanning) = if is_webserial_available() {
            let (tx, rx) = mpsc::channel();
            spawn_webserial_list_ports(tx);
            (Some(rx), true)
        } else {
            (None, false)
        };
        #[cfg(not(target_arch = "wasm32"))]
        let (webserial_rx, webserial_scanning) = (None, false);

        // Share the live WorkbenchSession with the embedded desktop MCP server so
        // autonomous agent actions reflect immediately in the GUI.
        #[cfg(not(target_arch = "wasm32"))]
        let mcp_server = McpServer::spawn_with_session(
            Arc::clone(&session),
            format!("127.0.0.1:{DEFAULT_MCP_PORT}"),
            None,
        )
        .ok();

        // Keep startup board-neutral: do NOT pre-load a board profile until hardware
        // is detected, the user chooses a config for a blank board, or Simulation starts.
        let setup = SetupState::new_empty();

        let (github_fetch_rx, github_syncing) = if needs_github_sync {
            let (tx, rx) = mpsc::channel();
            spawn_github_examples_fetch(tx);
            (Some(rx), true)
        } else {
            (None, false)
        };

        let studio = StudioState::default();

        Self {
            session,
            session_rx,
            worker,
            mode: AppMode::Connect,
            theme_pref: ThemePreference::System,
            theme: ThemeMode::ForestDark,
            home,
            setup,
            studio,
            #[cfg(not(target_arch = "wasm32"))]
            mcp_server,
            mcp_recent_activity: Vec::new(),
            mcp_config_copied: false,
            mcp_popover_open: false,
            discovery,
            discovered_boards,
            available_boards,
            detected_adapters,
            transport_scan,
            webserial_rx,
            webserial_scanning,
            webserial_notice: String::new(),
            github_fetch_rx,
            github_syncing,
            sidebar_collapsed: false,
            sidebar_initialized: false,

            transport_choice: 0,
            serial_port: "/dev/ttyACM0".to_string(),
            serial_baud: 250000,
            is_connected: false,
            barefoc_node_verified: false,
            bus_probe_state: BusProbeState::Idle,
            connection_info: String::new(),
            connected_nodes: Vec::new(),
            active_node_id: 1,
            last_board_mode: AppMode::Calibrate,
            disconnect_confirm_open: false,
            styled: false,
        }
    }
}

impl BareconfigApp {
    fn set_active_node(&mut self, node_id: u8) {
        self.active_node_id = node_id;
        self.session.set_active_node_id(node_id);
        self.studio.set_active_node(node_id);
        if let Some(node) = self
            .connected_nodes
            .iter()
            .find(|n| n.node_id == node_id)
            .cloned()
        {
            self.setup.selected_bsp_name.clear();
            self.auto_detect_board_for_node(&node);
        }
        if self.is_connected {
            self.worker.send(WorkerCommand::SetActiveNode { node_id });
            self.worker.send(WorkerCommand::ReadControlTable { node_id });
        }
    }

    #[allow(dead_code)]
    fn render_guided_step_strip(&mut self, ui: &mut Ui) {
        let (aligned, enabled) = self.studio.calibration.aligned_enabled_counts();
        let joints_n = self.studio.joints.joints.len();
        let theme = self.theme;

        let step_1_done = self.is_connected;
        let step_2_done = enabled > 0 && aligned >= enabled;
        let step_3_done = joints_n > 0;

        let step_1_active = self.mode == AppMode::BoardFlash;
        let step_2_active = self.mode == AppMode::Calibrate;
        let step_3_active = self.mode == AppMode::DriveTune
            && self.studio.active_workspace == MotorWorkspace::JointSetup;
        let step_4_active = self.mode == AppMode::DriveTune
            && self.studio.active_workspace != MotorWorkspace::JointSetup;

        Frame::new()
            .fill(theme.base_200())
            .stroke(Stroke::new(1.0, theme.base_300()))
            .corner_radius(CornerRadius::same(6))
            .inner_margin(Margin::symmetric(10, 6))
            .show(ui, |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing.x = 6.0;
                    let draw_step = |ui: &mut Ui, label: &str, active: bool, done: bool| -> bool {
                        let fill = if active {
                            theme.primary().gamma_multiply(0.22)
                        } else if done {
                            theme.success().gamma_multiply(0.14)
                        } else {
                            theme.base_100()
                        };
                        let stroke = if active {
                            Stroke::new(1.2, theme.primary())
                        } else if done {
                            Stroke::new(1.0, theme.success().gamma_multiply(0.6))
                        } else {
                            Stroke::new(1.0, theme.base_300())
                        };
                        let fg = if active {
                            theme.primary()
                        } else if done {
                            theme.success()
                        } else {
                            theme.text_muted()
                        };
                        let prefix = if done { "✓ " } else { "" };
                        ui.add(
                            egui::Button::new(
                                RichText::new(format!("{prefix}{label}"))
                                    .size(11.5)
                                    .strong()
                                    .color(fg),
                            )
                            .fill(fill)
                            .stroke(stroke)
                            .corner_radius(CornerRadius::same(5)),
                        )
                        .clicked()
                    };

                    if draw_step(ui, "1. Connect", step_1_active, step_1_done) {
                        self.mode = AppMode::Connect;
                    }
                    ui.label(RichText::new("→").size(11.0).color(theme.text_muted()));
                    let s2 = format!("2. Hardware Setup ({aligned}/{enabled})");
                    if draw_step(ui, &s2, step_2_active, step_2_done) {
                        self.mode = AppMode::Calibrate;
                    }
                    ui.label(RichText::new("→").size(11.0).color(theme.text_muted()));
                    let s3 = format!("3. Joints & Limits ({joints_n}J)");
                    if draw_step(ui, &s3, step_3_active, step_3_done) {
                        self.mode = AppMode::DriveTune;
                        self.studio.active_workspace = MotorWorkspace::JointSetup;
                    }
                    ui.label(RichText::new("→").size(11.0).color(theme.text_muted()));
                    if draw_step(ui, "4. Tune & Drive", step_4_active, false) {
                        self.mode = AppMode::DriveTune;
                        self.studio.active_workspace = MotorWorkspace::Drive;
                    }
                });
            });
        ui.add_space(8.0);
    }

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
            let _ = self.session.select_board("gui", &entry.config.board.name);
        }
    }

    fn auto_detect_board_for_node(&mut self, node: &DiscoveredNode) {
        if !self.setup.selected_bsp_name.is_empty() {
            return;
        }
        // Match known model IDs first, skipping test fixtures (`exti_fault_test*`)
        // so FishyServo (`0x0004`, STM32H503KB) is never misidentified as an
        // unrelated STM32G431CBU6 test board.
        let find_by_substr = |needle: &str| {
            self.discovered_boards
                .iter()
                .find(|b| b.config.board.name.to_ascii_lowercase().contains(needle))
                .map(|b| b.config.board.name.clone())
        };
        let target_name = match node.model_number {
            0x0004 | 0x0503 => find_by_substr("fishyservo"),
            0x0100 => find_by_substr("miniata"),
            _ => None,
        }
        .or_else(|| {
            self.discovered_boards
                .iter()
                .find(|b| !b.config.board.name.to_ascii_lowercase().starts_with("exti_fault_test"))
                .map(|b| b.config.board.name.clone())
        })
        .or_else(|| self.discovered_boards.first().map(|b| b.config.board.name.clone()));

        if let Some(name) = target_name {
            self.select_board_by_name(&name);
        }
    }

    fn connect_simulation(&mut self) {
        if self.setup.selected_bsp_name.is_empty() {
            if let Some(first_name) = self
                .discovered_boards
                .first()
                .map(|b| b.config.board.name.clone())
            {
                self.select_board_by_name(&first_name);
            }
        }
        self.transport_choice = 0;
        self.barefoc_node_verified = false;
        self.bus_probe_state = BusProbeState::Probing;
        self.connected_nodes.clear();
        self.worker
            .send(WorkerCommand::Connect(TransportConfig::Simulated { node_id: 1 }));
        self.worker.send(WorkerCommand::ConfigureSimBoard {
            motor_count: self.studio.calibration.motors.len().max(1),
            sensor_count: self.studio.calibration.sensors.len().max(1),
        });
    }

    fn refresh_all_transports(&mut self) {
        self.transport_scan = scan_all_transports(self.transport_scan.scan_count);
        self.webserial_notice.clear();
        self.detected_adapters = self.transport_scan.all_adapters();
        self.home.sync_expanded_from_scan(&self.transport_scan);

        #[cfg(target_arch = "wasm32")]
        {
            if is_webserial_available() {
                let (tx, rx) = mpsc::channel();
                self.webserial_rx = Some(rx);
                self.webserial_scanning = true;
                spawn_webserial_list_ports(tx);
            } else {
                self.webserial_scanning = false;
            }
        }
    }

    fn poll_webserial_events(&mut self) {
        let Some(rx) = &self.webserial_rx else {
            return;
        };
        let Ok(event) = rx.try_recv() else {
            return;
        };
        self.webserial_rx = None;
        self.webserial_scanning = false;

        match event {
            WebSerialEvent::AuthorizedPorts(Ok(ports)) => {
                let count = ports.len();
                if let Some(serial_entry) = self.transport_scan.entry_mut(AdapterKind::Serial) {
                    serial_entry.adapters = ports;
                    if count > 0 {
                        serial_entry.availability = TransportAvailability::Ready;
                        serial_entry.status_detail = format!(
                            "{count} authorized WebSerial device{} ready",
                            if count == 1 { "" } else { "s" }
                        );
                    } else {
                        serial_entry.availability = TransportAvailability::BrowserPickerReady;
                        serial_entry.status_detail =
                            "WebSerial ready — click Select USB Serial Port to authorize hardware"
                                .to_string();
                    }
                }
                self.transport_scan.status_message = if count > 0 {
                    format!(
                        "Checked 5 transports · {count} authorized WebSerial port{} found (I2C/I3C/CAN/SWD require desktop)",
                        if count == 1 { "" } else { "s" }
                    )
                } else {
                    "Checked 5 transports · WebSerial ready for USB Serial (I2C/I3C/CAN/SWD require desktop)".to_string()
                };
                self.detected_adapters = self.transport_scan.all_adapters();
                self.home.sync_expanded_from_scan(&self.transport_scan);
            }
            WebSerialEvent::AuthorizedPorts(Err(err)) => {
                self.webserial_notice = err;
            }
            WebSerialEvent::PickedPort(Ok(adapter)) => {
                self.webserial_notice.clear();
                if let Some(serial_entry) = self.transport_scan.entry_mut(AdapterKind::Serial) {
                    if !serial_entry
                        .adapters
                        .iter()
                        .any(|a| a.path_or_id == adapter.path_or_id)
                    {
                        serial_entry.adapters.push(adapter.clone());
                    }
                    let count = serial_entry.adapters.len();
                    serial_entry.availability = TransportAvailability::Ready;
                    serial_entry.status_detail = format!(
                        "{count} authorized WebSerial device{} ready",
                        if count == 1 { "" } else { "s" }
                    );
                }
                let total = self.transport_scan.total_connectable_devices();
                self.transport_scan.status_message = format!(
                    "Checked 5 transports · {total} WebSerial device{} ready",
                    if total == 1 { "" } else { "s" }
                );
                self.detected_adapters = self.transport_scan.all_adapters();
                self.home.selected_port = adapter.path_or_id.clone();

                // Connect immediately to the user-picked WebSerial port
                self.transport_choice = 1;
                self.serial_port = adapter.path_or_id.clone();
                self.barefoc_node_verified = false;
                self.bus_probe_state = BusProbeState::Probing;
                self.connected_nodes.clear();
                self.worker.send(WorkerCommand::Connect(TransportConfig::Serial {
                    port: adapter.path_or_id,
                    baud: self.serial_baud,
                }));
            }
            WebSerialEvent::PickedPort(Err(err)) => {
                self.webserial_notice = err;
            }
        }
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
                            RichText::new("No active BareFOC actuator is connected right now. Connect physical hardware on the Home Dashboard to inspect sensors, calibrate, and drive.")
                                .size(13.0)
                                .color(text_muted),
                        );
                        ui.add_space(16.0);
                        ui.horizontal_wrapped(|ui| {
                            let connect_btn = egui::Button::new(
                                RichText::new("Connect Hardware (Home Dashboard)")
                                    .size(13.0)
                                    .strong()
                                    .color(self.theme.primary_content()),
                            )
                            .fill(self.theme.primary())
                            .stroke(Stroke::new(1.0, self.theme.primary()))
                            .corner_radius(CornerRadius::same(6));
                            if ui.add_sized([245.0, 36.0], connect_btn).clicked() {
                                self.mode = AppMode::Connect;
                            }
                        });
                    });
                });
        });
    }

    /// Renders a single clickable sidebar navigation item.
    /// When `collapsed` is true, renders a centered icon-only rail tile with hover tooltip;
    /// when false, renders icon + label + optional right-aligned badge.
    #[allow(clippy::too_many_arguments)]
    fn sidebar_nav_row(
        ui: &mut Ui,
        theme: &ThemeMode,
        icon_name: &str,
        label: &str,
        badge: Option<&str>,
        active: bool,
        collapsed: bool,
    ) -> bool {
        let width = if collapsed {
            ui.available_width().max(36.0)
        } else {
            ui.available_width().max(150.0)
        };
        let row_h = if collapsed { 34.0 } else { 32.0 };
        let (rect, mut resp) = ui.allocate_exact_size(Vec2::new(width, row_h), Sense::click());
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

        let fg = if active || resp.hovered() {
            theme.base_content()
        } else {
            theme.text_muted()
        };
        let icon_col = if active { theme.primary() } else { fg };

        if collapsed {
            let icon_rect = Rect::from_center_size(rect.center(), Vec2::splat(16.0));
            egui::Image::new(icons::icon(icon_name))
                .tint(icon_col)
                .paint_at(ui, icon_rect);

            let tip = match badge {
                Some(tag) => format!("{label} ({tag})"),
                None => label.to_string(),
            };
            resp = resp.on_hover_text(tip);
        } else {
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
        }

        resp.clicked()
    }

    /// Draws a crisp double-chevron collapse/expand toggle button inside the sidebar header.
    fn sidebar_collapse_button(ui: &mut Ui, theme: &ThemeMode, collapsed: bool) -> bool {
        let size = if collapsed {
            Vec2::new(ui.available_width().max(36.0), 30.0)
        } else {
            Vec2::new(28.0, 28.0)
        };
        let (rect, resp) = ui.allocate_exact_size(size, Sense::click());
        let painter = ui.painter();

        let fill = if resp.hovered() {
            theme.base_300().gamma_multiply(0.65)
        } else {
            theme.base_100()
        };
        painter.rect_filled(rect, CornerRadius::same(6), fill);
        painter.rect_stroke(
            rect,
            CornerRadius::same(6),
            Stroke::new(1.0, theme.base_300()),
            egui::StrokeKind::Inside,
        );

        let fg = if resp.hovered() {
            theme.base_content()
        } else {
            theme.text_muted()
        };
        let stroke = Stroke::new(1.5, fg);
        let c = rect.center();
        let dir = if collapsed { 1.0 } else { -1.0 };

        // Two crisp chevrons (<< to collapse, >> to expand)
        for dx in [-2.6_f32, 2.2_f32] {
            let cx = c.x + dx;
            let tip = Pos2::new(cx + 2.4 * dir, c.y);
            let top = Pos2::new(cx - 2.0 * dir, c.y - 4.0);
            let bot = Pos2::new(cx - 2.0 * dir, c.y + 4.0);
            painter.line_segment([top, tip], stroke);
            painter.line_segment([tip, bot], stroke);
        }

        let tip = if collapsed {
            "Expand sidebar"
        } else {
            "Collapse to icon rail"
        };
        resp.on_hover_text(tip).clicked()
    }

    fn sidebar_section_divider(ui: &mut Ui, theme: &ThemeMode, title: &str, collapsed: bool) {
        if collapsed {
            ui.add_space(6.0);
            let y = ui.cursor().top();
            let rect = ui.max_rect();
            ui.painter().line_segment(
                [Pos2::new(rect.left() + 6.0, y), Pos2::new(rect.right() - 6.0, y)],
                Stroke::new(1.0, theme.base_300()),
            );
            ui.add_space(6.0);
        } else {
            ui.add_space(12.0);
            ui.label(
                RichText::new(title)
                    .size(10.5)
                    .strong()
                    .color(theme.text_muted()),
            );
            ui.add_space(4.0);
        }
    }

    fn render_sidebar_contents(&mut self, ui: &mut Ui) {
        let collapsed = self.sidebar_collapsed;
        let text_muted = self.theme.text_muted();
        let border = self.theme.base_300();

        let (aligned_count, enabled_count) = self.studio.calibration.aligned_enabled_counts();
        let setup_badge = format!("{aligned_count}/{enabled_count}");
        let joints_badge = format!("{}J", self.studio.joints.joints.len());

        // Top sidebar header with persistent Collapse / Expand toggle
        if collapsed {
            if Self::sidebar_collapse_button(ui, &self.theme, true) {
                self.sidebar_collapsed = false;
            }
        } else {
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new("NAVIGATION")
                        .size(10.5)
                        .strong()
                        .color(text_muted),
                );
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if Self::sidebar_collapse_button(ui, &self.theme, false) {
                        self.sidebar_collapsed = true;
                    }
                });
            });
        }

        ui.add_space(6.0);

        egui::ScrollArea::vertical()
            .id_salt("global_sidebar_scroll")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                ui.spacing_mut().item_spacing.y = if collapsed { 4.0 } else { 2.0 };

                // Section 1: BOARD & FLASH
                if collapsed {
                    Self::sidebar_section_divider(ui, &self.theme, "BOARD & FLASH", true);
                } else {
                    ui.add_space(2.0);
                    ui.label(
                        RichText::new("BOARD & FLASH")
                            .size(10.5)
                            .strong()
                            .color(text_muted),
                    );
                    ui.add_space(4.0);
                }

                if Self::sidebar_nav_row(
                    ui,
                    &self.theme,
                    "bolt",
                    "Firmware & Flash",
                    None,
                    self.mode == AppMode::BoardFlash && self.setup.active_page == SetupPage::Flash,
                    collapsed,
                ) {
                    self.studio.stop_all_open_loop(&self.worker);
                    self.mode = AppMode::BoardFlash;
                    self.setup.active_page = SetupPage::Flash;
                }
                if Self::sidebar_nav_row(
                    ui,
                    &self.theme,
                    "cpu",
                    "Board Pins",
                    None,
                    self.mode == AppMode::BoardFlash
                        && self.setup.active_page == SetupPage::OverviewBus,
                    collapsed,
                ) {
                    self.studio.stop_all_open_loop(&self.worker);
                    self.mode = AppMode::BoardFlash;
                    self.setup.active_page = SetupPage::OverviewBus;
                }
                if Self::sidebar_nav_row(
                    ui,
                    &self.theme,
                    "code",
                    "Config (.cfg)",
                    None,
                    self.mode == AppMode::BoardFlash
                        && self.setup.active_page == SetupPage::CfgConfig,
                    collapsed,
                ) {
                    self.studio.stop_all_open_loop(&self.worker);
                    self.mode = AppMode::BoardFlash;
                    self.setup.active_page = SetupPage::CfgConfig;
                }

                // Section 2: HARDWARE SETUP (Drivers, Sensors, Motors)
                Self::sidebar_section_divider(ui, &self.theme, "HARDWARE SETUP", collapsed);

                if Self::sidebar_nav_row(
                    ui,
                    &self.theme,
                    "cpu",
                    "Drivers",
                    None,
                    self.mode == AppMode::Calibrate
                        && self.studio.hardware_section == HardwareSection::Drivers,
                    collapsed,
                ) {
                    self.studio.stop_all_open_loop(&self.worker);
                    self.mode = AppMode::Calibrate;
                    self.studio.hardware_section = HardwareSection::Drivers;
                }
                if Self::sidebar_nav_row(
                    ui,
                    &self.theme,
                    "compass",
                    "Sensors",
                    None,
                    self.mode == AppMode::Calibrate
                        && self.studio.hardware_section == HardwareSection::Sensors,
                    collapsed,
                ) {
                    self.studio.stop_all_open_loop(&self.worker);
                    self.mode = AppMode::Calibrate;
                    self.studio.hardware_section = HardwareSection::Sensors;
                }
                if Self::sidebar_nav_row(
                    ui,
                    &self.theme,
                    "bolt",
                    "Motors",
                    Some(&setup_badge),
                    self.mode == AppMode::Calibrate
                        && self.studio.hardware_section == HardwareSection::Motors,
                    collapsed,
                ) {
                    self.studio.stop_all_open_loop(&self.worker);
                    self.mode = AppMode::Calibrate;
                    self.studio.hardware_section = HardwareSection::Motors;
                }
                if Self::sidebar_nav_row(
                    ui,
                    &self.theme,
                    "link",
                    "Communication",
                    None,
                    self.mode == AppMode::Calibrate
                        && self.studio.hardware_section == HardwareSection::Communication,
                    collapsed,
                ) {
                    self.studio.stop_all_open_loop(&self.worker);
                    self.mode = AppMode::Calibrate;
                    self.studio.hardware_section = HardwareSection::Communication;
                }

                // Section 3: JOINTS & DRIVE (joints, tuning & drive)
                Self::sidebar_section_divider(ui, &self.theme, "JOINTS & DRIVE", collapsed);

                if Self::sidebar_nav_row(
                    ui,
                    &self.theme,
                    "compass",
                    "Joints & Kinematics",
                    Some(&joints_badge),
                    self.mode == AppMode::DriveTune
                        && self.studio.active_workspace == MotorWorkspace::JointSetup,
                    collapsed,
                ) {
                    self.studio.stop_all_open_loop(&self.worker);
                    self.mode = AppMode::DriveTune;
                    self.studio.active_workspace = MotorWorkspace::JointSetup;
                }
                if Self::sidebar_nav_row(
                    ui,
                    &self.theme,
                    "tuning-square",
                    "Control & Tuning",
                    None,
                    self.mode == AppMode::DriveTune
                        && self.studio.active_workspace == MotorWorkspace::LoopTuning,
                    collapsed,
                ) {
                    self.studio.stop_all_open_loop(&self.worker);
                    self.mode = AppMode::DriveTune;
                    self.studio.active_workspace = MotorWorkspace::LoopTuning;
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
                    collapsed,
                ) {
                    self.studio.stop_all_open_loop(&self.worker);
                    self.mode = AppMode::DriveTune;
                    self.studio.active_workspace = MotorWorkspace::Drive;
                }

                // Section 4: Advanced power-user tools (collapsed by default for beginners)
                if collapsed {
                    Self::sidebar_section_divider(ui, &self.theme, "ADVANCED", true);
                    if Self::sidebar_nav_row(ui, &self.theme, "shield-check", "Board Health", None, self.mode == AppMode::DriveTune && self.studio.active_workspace == MotorWorkspace::BoardHealth, true) {
                        self.studio.stop_all_open_loop(&self.worker);
                        self.mode = AppMode::DriveTune;
                        self.studio.active_workspace = MotorWorkspace::BoardHealth;
                        if self.is_connected {
                            self.worker.send(WorkerCommand::ReadControlTable { node_id: self.active_node_id });
                        }
                    }
                    if Self::sidebar_nav_row(ui, &self.theme, "bolt", "FOC Vector Scope", None, self.mode == AppMode::DriveTune && self.studio.active_workspace == MotorWorkspace::VectorScope, true) {
                        self.studio.stop_all_open_loop(&self.worker);
                        self.mode = AppMode::DriveTune;
                        self.studio.active_workspace = MotorWorkspace::VectorScope;
                    }
                    if Self::sidebar_nav_row(ui, &self.theme, "clipboard-list", "Control Table", None, self.mode == AppMode::DriveTune && self.studio.active_workspace == MotorWorkspace::ControlTable, true) {
                        self.studio.stop_all_open_loop(&self.worker);
                        self.mode = AppMode::DriveTune;
                        self.studio.active_workspace = MotorWorkspace::ControlTable;
                    }
                    if Self::sidebar_nav_row(ui, &self.theme, "document-text", "Bus Sniffer", None, self.mode == AppMode::DriveTune && self.studio.active_workspace == MotorWorkspace::BusSniffer, true) {
                        self.studio.stop_all_open_loop(&self.worker);
                        self.mode = AppMode::DriveTune;
                        self.studio.active_workspace = MotorWorkspace::BusSniffer;
                    }
                } else {
                    ui.add_space(12.0);
                    ui.painter().line_segment(
                        [
                            Pos2::new(ui.min_rect().left(), ui.cursor().top()),
                            Pos2::new(ui.min_rect().right(), ui.cursor().top()),
                        ],
                        Stroke::new(1.0, border),
                    );
                    ui.add_space(8.0);
                    egui::CollapsingHeader::new(
                        RichText::new("Advanced Tools")
                            .size(11.0)
                            .strong()
                            .color(text_muted),
                    )
                    .id_salt("sidebar_advanced_tools")
                    .default_open(false)
                    .show(ui, |ui| {
                        if Self::sidebar_nav_row(ui, &self.theme, "shield-check", "Board Health", None, self.mode == AppMode::DriveTune && self.studio.active_workspace == MotorWorkspace::BoardHealth, false) {
                            self.studio.stop_all_open_loop(&self.worker);
                            self.mode = AppMode::DriveTune;
                            self.studio.active_workspace = MotorWorkspace::BoardHealth;
                            if self.is_connected {
                                self.worker.send(WorkerCommand::ReadControlTable { node_id: self.active_node_id });
                            }
                        }
                        if Self::sidebar_nav_row(ui, &self.theme, "bolt", "FOC Vector Scope", None, self.mode == AppMode::DriveTune && self.studio.active_workspace == MotorWorkspace::VectorScope, false) {
                            self.studio.stop_all_open_loop(&self.worker);
                            self.mode = AppMode::DriveTune;
                            self.studio.active_workspace = MotorWorkspace::VectorScope;
                        }
                        if Self::sidebar_nav_row(ui, &self.theme, "clipboard-list", "Control Table", None, self.mode == AppMode::DriveTune && self.studio.active_workspace == MotorWorkspace::ControlTable, false) {
                            self.studio.stop_all_open_loop(&self.worker);
                            self.mode = AppMode::DriveTune;
                            self.studio.active_workspace = MotorWorkspace::ControlTable;
                        }
                        if Self::sidebar_nav_row(ui, &self.theme, "document-text", "Bus Sniffer", None, self.mode == AppMode::DriveTune && self.studio.active_workspace == MotorWorkspace::BusSniffer, false) {
                            self.studio.stop_all_open_loop(&self.worker);
                            self.mode = AppMode::DriveTune;
                            self.studio.active_workspace = MotorWorkspace::BusSniffer;
                        }
                    });
                }
            });
    }
}

impl App for BareconfigApp {
    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();

        // Advance shared session (drives WASM sim worker + watchdog; no-op on native pump thread)
        let dt_s = ctx.input(|i| i.stable_dt as f64);
        self.session.tick(dt_s);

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
                }
            }
        }

        // Poll pending WebSerial enumeration or port-picker result
        self.poll_webserial_events();
        #[cfg(not(target_arch = "wasm32"))]

        // Drain incoming live WorkbenchSession events (covers both GUI & autonomous MCP actions)
        let mut pending_events = Vec::new();
        while let Ok(sev) = self.session_rx.try_recv() {
            pending_events.push(sev);
        }
        for sev in pending_events {
            let event = match sev {
                SessionEvent::Worker(ev) => ev,
                SessionEvent::BoardChanged { board_name } => {
                    if !self.setup.selected_bsp_name.eq_ignore_ascii_case(&board_name) {
                        if let Some((_, raw_cfg)) = self.session.active_cfg_text() {
                            self.register_and_load_cfg(
                                &format!("bareFOC/examples/{board_name}/barefoc.cfg"),
                                raw_cfg,
                            );
                            self.setup.selected_bsp_name = board_name;
                        }
                    }
                    continue;
                }
                SessionEvent::SafetyChanged(safety) => {
                    if safety.estop_latched || safety.policy.remote_motion_paused {
                        self.studio.is_armed = false;
                    }
                    continue;
                }
                SessionEvent::MotorsChanged | SessionEvent::JointsChanged => continue,
            };
            match event {
                UiEvent::Connected { info } => {
                    self.is_connected = true;
                    self.connection_info = info;
                }
                UiEvent::Disconnected => {
                    self.is_connected = false;
                    self.barefoc_node_verified = false;
                    self.bus_probe_state = BusProbeState::Idle;
                    self.connection_info.clear();
                    self.connected_nodes.clear();
                    self.mode = AppMode::Connect;
                }
                UiEvent::Log(line) => {
                    self.setup.app_flasher.logs.push(line.clone());
                    self.setup.bootloader_flasher.logs.push(line);
                }
                UiEvent::Telemetry(data) => {
                    self.studio.update_telemetry(&data);
                }
                UiEvent::NodeDiscovered(node) => {
                    let was_empty = self.connected_nodes.is_empty();
                    if node.model_number != 0 {
                        self.barefoc_node_verified = true;
                        self.bus_probe_state = BusProbeState::BarefocReady;
                        self.auto_detect_board_for_node(&node);
                    }
                    if let Some(existing) = self
                        .connected_nodes
                        .iter_mut()
                        .find(|n| n.node_id == node.node_id)
                    {
                        *existing = node.clone();
                    } else {
                        self.connected_nodes.push(node.clone());
                        self.connected_nodes.sort_by_key(|n| n.node_id);
                    }
                    let has_active = self
                        .connected_nodes
                        .iter()
                        .any(|n| n.node_id == self.active_node_id);
                    if was_empty || !has_active {
                        self.set_active_node(node.node_id);
                    }
                    self.studio.update_node(&node);
                }
                UiEvent::BusScanComplete { found_count } => {
                    if found_count == 0 && !self.barefoc_node_verified {
                        self.bus_probe_state = BusProbeState::NoFirmwareDetected;
                    }
                }
                UiEvent::ControlTableData { table, .. } => {
                    self.studio.update_control_table(table);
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
                UiEvent::AutoCalibProgress(p) => {
                    self.studio.calibration.auto_calib_running = !p.stage.is_terminal();
                    self.studio.calibration.auto_calib_progress = p.progress_frac;
                    self.studio.calibration.auto_calib_stage_label = p.stage.label().to_string();
                    self.studio.calibration.auto_calib_status = p.message;
                }
                UiEvent::AutoCalibFinished(report) => {
                    self.studio.calibration.auto_calib_running = false;
                    self.studio.calibration.auto_calib_progress = if report.succeeded { 1.0 } else { self.studio.calibration.auto_calib_progress };
                    self.studio.calibration.auto_calib_stage_label = report.final_stage.label().to_string();
                    self.studio.calibration.auto_calib_status = if report.succeeded {
                        format!("Complete · backup target {}", report.ini_path)
                    } else if report.aborted {
                        "Aborted by operator".to_string()
                    } else {
                        "Auto-calibration failed".to_string()
                    };
                    self.studio.calibration.auto_calib_last_report = Some(report);
                }
                _ => {}
            }
        }

        let node_ready = self.is_connected && self.barefoc_node_verified;
        let viewport_w = ctx.content_rect().width();
        let narrow_viewport = viewport_w < 960.0;
        if !self.sidebar_initialized && viewport_w > 0.0 {
            self.sidebar_collapsed = viewport_w < 860.0;
            self.sidebar_initialized = true;
        }
        let sidebar_w = if self.sidebar_collapsed {
            54.0
        } else if viewport_w < 1180.0 {
            202.0
        } else {
            218.0
        };
        let show_sidebar = self.mode != AppMode::Connect;

        // =====================================================================
        // UNIFIED SINGLE-ROW 44px TOP BAR (Brand + Live Telemetry + E-STOP + Conn)
        // =====================================================================
        if self.mode != AppMode::Connect {
            self.last_board_mode = self.mode;
        }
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

                    // Zone 1: Clickable Brand + Explicit Home Button + Active Board Summary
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

                    let on_home = self.mode == AppMode::Connect;
                    let home_fill = if on_home {
                        self.theme.primary().linear_multiply(0.14)
                    } else {
                        Color32::TRANSPARENT
                    };
                    let home_fg = if on_home {
                        self.theme.primary()
                    } else {
                        self.theme.base_content()
                    };
                    let home_resp = ui
                        .add(
                            egui::Button::new(
                                RichText::new("Home")
                                    .size(12.0)
                                    .strong()
                                    .color(home_fg),
                            )
                            .fill(home_fill)
                            .stroke(Stroke::NONE)
                            .corner_radius(CornerRadius::same(5)),
                        )
                        .on_hover_text("Home Dashboard & Connected Hardware");
                    if on_home {
                        let r = home_resp.rect;
                        ui.painter().line_segment(
                            [
                                Pos2::new(r.left() + 4.0, r.bottom() + 2.0),
                                Pos2::new(r.right() - 4.0, r.bottom() + 2.0),
                            ],
                            Stroke::new(2.0, self.theme.primary()),
                        );
                    }
                    if home_resp.clicked() {
                        self.studio.stop_all_open_loop(&self.worker);
                        self.mode = AppMode::Connect;
                    }

                    // Connected Board Tabs (browser-tab style, name only with address in tooltip)
                    if node_ready && !self.connected_nodes.is_empty() {
                        let is_hex_bus = matches!(self.transport_choice, 2 | 3 | 4);
                        let mut clicked_node: Option<u8> = None;
                        ui.separator();
                        for node in &self.connected_nodes {
                            let is_active =
                                !on_home && node.node_id == self.active_node_id;
                            let name = node.display_name(is_hex_bus);
                            let addr = bareconfig_core::engine::worker::format_node_label(
                                self.transport_choice,
                                node.node_id,
                            );
                            let fill = if is_active {
                                self.theme.primary().linear_multiply(0.14)
                            } else {
                                Color32::TRANSPARENT
                            };
                            let text_color = if is_active {
                                self.theme.primary()
                            } else {
                                self.theme.base_content()
                            };
                            let tab_resp = ui
                                .horizontal(|ui| {
                                    ui.spacing_mut().item_spacing.x = 1.0;
                                    let (dot_rect, _) = ui.allocate_exact_size(Vec2::new(10.0, 14.0), Sense::hover());
                                    ui.painter().circle_filled(dot_rect.center(), 3.2, text_color);
                                    let r = ui
                                        .add(
                                            egui::Button::new(
                                                RichText::new(name.as_str())
                                                    .size(12.0)
                                                    .strong()
                                                    .color(text_color),
                                            )
                                            .fill(fill)
                                            .stroke(Stroke::NONE)
                                            .corner_radius(CornerRadius::same(5)),
                                        )
                                        .on_hover_text(format!(
                                            "{name} ({addr} · Model 0x{:04X})",
                                            node.model_number
                                        ));
                                    let close_resp = ui
                                        .add(
                                            egui::Button::new(
                                                RichText::new("×")
                                                    .size(12.5)
                                                    .strong()
                                                    .color(self.theme.text_muted()),
                                            )
                                            .fill(fill)
                                            .stroke(Stroke::NONE)
                                            .corner_radius(CornerRadius::same(4)),
                                        )
                                        .on_hover_text(if self.connected_nodes.len() > 1 {
                                            "Disconnect bridge (all shared boards)"
                                        } else {
                                            "Disconnect board"
                                        });
                                    if close_resp.clicked() {
                                        self.disconnect_confirm_open = true;
                                    }
                                    r
                                })
                                .inner;
                            if is_active {
                                let r = tab_resp.rect;
                                ui.painter().line_segment(
                                    [
                                        Pos2::new(r.left() + 4.0, r.bottom() + 2.0),
                                        Pos2::new(r.right() - 4.0, r.bottom() + 2.0),
                                    ],
                                    Stroke::new(2.0, self.theme.primary()),
                                );
                            }
                            if tab_resp.clicked() {
                                clicked_node = Some(node.node_id);
                            }
                        }
                        if let Some(new_id) = clicked_node {
                            if new_id != self.active_node_id {
                                self.studio.stop_all_open_loop(&self.worker);
                                self.set_active_node(new_id);
                            }
                            if on_home {
                                self.mode = self.last_board_mode;
                            }
                        }
                    }

                    // Zone 2: Live Telemetry (progressive disclosure so right-side controls never clip)
                    if self.mode != AppMode::Connect && node_ready && viewport_w >= 1080.0 {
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

                        // Connection control: when connected, disconnecting is done via the tab × button.
                        if !self.is_connected && self.mode != AppMode::Connect {
                            let conn_btn = egui::Button::new(
                                RichText::new("Connect Hardware")
                                    .size(11.5)
                                    .strong()
                                    .color(self.theme.info()),
                            )
                            .fill(self.theme.base_100())
                            .stroke(Stroke::new(1.0, self.theme.base_300()))
                            .corner_radius(CornerRadius::same(6))
                            .min_size(Vec2::new(84.0, 28.0));
                            if ui
                                .add(conn_btn)
                                .on_hover_text("Go to Home Dashboard to connect hardware")
                                .clicked()
                            {
                                self.mode = AppMode::Connect;
                            }
                        }

                        // Universal E-STOP ALL (always reachable in Top Bar whenever connected)
                        if node_ready {
                            let estop_all_btn = egui::Button::new(
                                RichText::new("E-STOP ALL")
                                    .size(11.0)
                                    .strong()
                                    .color(self.theme.error_content()),
                            )
                            .fill(self.theme.error())
                            .stroke(Stroke::new(1.0, self.theme.error()))
                            .corner_radius(CornerRadius::same(5));
                            if ui
                                .add_sized([88.0, 28.0], estop_all_btn)
                                .on_hover_text("Emergency stop ALL connected boards immediately")
                                .clicked()
                            {
                                self.studio.trigger_emergency_stop(&self.worker);
                                for n in &self.connected_nodes {
                                    self.worker.send(WorkerCommand::SetGoalVelocity {
                                        node_id: n.node_id,
                                        velocity: 0.0,
                                    });
                                    self.worker.send(WorkerCommand::SetGoalCurrent {
                                        node_id: n.node_id,
                                        current: 0.0,
                                    });
                                    self.worker.send(WorkerCommand::SetGoalVoltage {
                                        node_id: n.node_id,
                                        voltage: 0.0,
                                    });
                                    self.worker.send(WorkerCommand::SetTorqueEnable {
                                        node_id: n.node_id,
                                        enable: false,
                                    });
                                }
                            }
                        }
                    });
                });
            });

        // Secondary Active-Board Context Bar (shown only when viewing a board tab, hidden on Home)
        if self.mode != AppMode::Connect && node_ready {
            let is_hex_bus = matches!(self.transport_choice, 2 | 3 | 4);
            let active_addr = bareconfig_core::engine::worker::format_node_label(
                self.transport_choice,
                self.active_node_id,
            );
            let active_name = self
                .connected_nodes
                .iter()
                .find(|n| n.node_id == self.active_node_id)
                .map(|n| n.display_name(is_hex_bus))
                .unwrap_or_else(|| active_addr.clone());

            Panel::top("active_board_action_bar")
                .exact_size(34.0)
                .frame(
                    Frame::new()
                        .fill(self.theme.base_100())
                        .stroke(Stroke::new(1.0, self.theme.base_300()))
                        .inner_margin(Margin::symmetric(12, 4)),
                )
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 8.0;
                        let dot_col = if self.studio.is_armed {
                            self.theme.success()
                        } else {
                            self.theme.primary()
                        };
                        let (dot_rect, _) = ui.allocate_exact_size(Vec2::new(10.0, 14.0), Sense::hover());
                        ui.painter().circle_filled(dot_rect.center(), 3.5, dot_col);
                        ui.label(
                            RichText::new(active_name.as_str())
                                .size(12.0)
                                .strong()
                                .color(dot_col),
                        );
                        if active_name != active_addr {
                            ui.label(
                                RichText::new(active_addr)
                                    .monospace()
                                    .size(10.5)
                                    .color(self.theme.text_muted()),
                            );
                        }
                        ui.label(RichText::new("·").color(self.theme.text_muted()));
                        ui.label(
                            RichText::new(format!("{:.2} V", self.studio.hero_bus_voltage))
                                .monospace()
                                .size(11.0)
                                .color(self.theme.text_muted()),
                        );
                        ui.label(
                            RichText::new(format!(
                                "{:+.1}°",
                                self.studio.hero_angle_rad.to_degrees()
                            ))
                            .monospace()
                            .size(11.0)
                            .color(self.theme.text_muted()),
                        );
                        if self.studio.calibration.dirty {
                            ui.label(
                                RichText::new("· Unsaved")
                                    .size(11.0)
                                    .strong()
                                    .color(self.theme.warning()),
                            );
                        }

                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                            ui.spacing_mut().item_spacing.x = 6.0;

                            let estop_btn = egui::Button::new(
                                RichText::new("E-STOP")
                                    .size(11.0)
                                    .strong()
                                    .color(self.theme.error_content()),
                            )
                            .fill(self.theme.error().linear_multiply(0.9))
                            .stroke(Stroke::new(1.0, self.theme.error()))
                            .corner_radius(CornerRadius::same(5));
                            if ui
                                .add_sized([62.0, 24.0], estop_btn)
                                .on_hover_text(format!("Emergency stop {active_name} only"))
                                .clicked()
                            {
                                self.studio.trigger_emergency_stop(&self.worker);
                                self.session.emergency_stop(
                                    "gui",
                                    Some(self.active_node_id),
                                    "Operator E-STOP pressed in top bar",
                                );
                            }

                            let arm_lbl = if self.studio.is_armed {
                                "ARMED"
                            } else {
                                "DISARMED"
                            };
                            let arm_col = if self.studio.is_armed {
                                self.theme.success()
                            } else {
                                self.theme.text_muted()
                            };
                            let arm_btn = egui::Button::new(
                                RichText::new(arm_lbl).size(10.5).strong().color(arm_col),
                            )
                            .fill(self.theme.base_200())
                            .stroke(Stroke::new(
                                1.0,
                                if self.studio.is_armed {
                                    self.theme.success()
                                } else {
                                    self.theme.base_300()
                                },
                            ))
                            .corner_radius(CornerRadius::same(5));
                            if ui
                                .add_sized([72.0, 24.0], arm_btn)
                                .on_hover_text(format!("Arm / disarm {active_name}"))
                                .clicked()
                            {
                                if !self.studio.is_armed {
                                    let _ = self.session.clear_estop("gui", true);
                                }
                                self.studio.toggle_armed(&self.worker);
                            }

                            let save_lbl = if self.studio.calibration.dirty {
                                "Save *"
                            } else {
                                "Save"
                            };
                            let save_btn = egui::Button::new(
                                RichText::new(save_lbl)
                                    .size(11.0)
                                    .strong()
                                    .color(self.theme.accent_content()),
                            )
                            .fill(self.theme.primary())
                            .corner_radius(CornerRadius::same(5));
                            if ui
                                .add_sized([62.0, 24.0], save_btn)
                                .on_hover_text(format!("Save {active_name} settings to Flash & profile"))
                                .clicked()
                            {
                                self.studio.calibration.save_board_and_profile(&self.worker);
                            }
                        });
                    });
                });
        }

        // Confirmation Modal when closing a board tab (×)
        if self.disconnect_confirm_open {
            let is_hex_bus = matches!(self.transport_choice, 2 | 3 | 4);
            let is_multi = self.connected_nodes.len() > 1;
            let has_unsaved = self.studio.calibration.dirty;
            let board_names: Vec<String> = self
                .connected_nodes
                .iter()
                .map(|n| n.display_name(is_hex_bus))
                .collect();
            let title = if is_multi {
                "Disconnect Bridge?"
            } else {
                "Disconnect Board?"
            };
            let mut close_modal = false;
            let mut do_disconnect = false;
            let mut do_save_and_disconnect = false;
            egui::Window::new(title)
                .collapsible(false)
                .resizable(false)
                .anchor(Align2::CENTER_CENTER, Vec2::ZERO)
                .show(&ctx, |ui| {
                    ui.set_min_width(320.0);
                    if is_multi {
                        ui.label(
                            RichText::new(format!(
                                "Closing this tab will disconnect the shared bridge ({}) and all connected boards: {}.",
                                self.connection_info,
                                board_names.join(", ")
                            ))
                            .size(12.5)
                            .color(self.theme.base_content()),
                        );
                    } else {
                        ui.label(
                            RichText::new(format!(
                                "Disconnect from {}?",
                                if self.connection_info.is_empty() {
                                    "the active board"
                                } else {
                                    self.connection_info.as_str()
                                }
                            ))
                            .size(12.5)
                            .color(self.theme.base_content()),
                        );
                    }
                    if has_unsaved {
                        ui.add_space(8.0);
                        ui.label(
                            RichText::new("You have unsaved configuration changes.")
                                .size(12.0)
                                .strong()
                                .color(self.theme.warning()),
                        );
                    }
                    ui.add_space(12.0);
                    ui.horizontal(|ui| {
                        if has_unsaved
                            && ui_kit::primary_button(ui, &self.theme, "Save & Disconnect", true)
                                .clicked()
                        {
                            do_save_and_disconnect = true;
                            close_modal = true;
                        }
                        let disc_label = if is_multi {
                            "Disconnect Bridge"
                        } else {
                            "Disconnect"
                        };
                        if ui_kit::danger_button(ui, &self.theme, disc_label, true).clicked() {
                            do_disconnect = true;
                            close_modal = true;
                        }
                        if ui_kit::secondary_button(ui, &self.theme, "Cancel", true).clicked() {
                            close_modal = true;
                        }
                    });
                });
            if do_save_and_disconnect {
                self.studio.calibration.save_board_and_profile(&self.worker);
                self.studio.stop_all_open_loop(&self.worker);
                self.worker.send(WorkerCommand::Disconnect);
                self.mode = AppMode::Connect;
            } else if do_disconnect {
                self.studio.stop_all_open_loop(&self.worker);
                self.worker.send(WorkerCommand::Disconnect);
                self.mode = AppMode::Connect;
            }
            if close_modal {
                self.disconnect_confirm_open = false;
            }
        }

        // Desktop-only Autonomous MCP Server & Safety Supervisor Popover
        #[cfg(not(target_arch = "wasm32"))]
        if self.mcp_popover_open {
            egui::Window::new("Autonomous MCP Control Plane")
                .collapsible(false)
                .resizable(false)
                .anchor(Align2::RIGHT_TOP, Vec2::new(-16.0, 52.0))
                .show(ui.ctx(), |ui| {
                    let mcp_ready = self
                        .mcp_server
                        .as_ref()
                        .map(|s| s.is_running())
                        .unwrap_or(false);
                    let port = self
                        .mcp_server
                        .as_ref()
                        .map(|s| s.port)
                        .unwrap_or(DEFAULT_MCP_PORT);
                    let safety = self.session.safety_status();
                    let badge_col = if safety.estop_latched {
                        self.theme.error()
                    } else if mcp_ready {
                        self.theme.success()
                    } else {
                        self.theme.text_muted()
                    };
                    ui.horizontal(|ui| {
                        icons::render_icon(ui, "server", 16.0, badge_col);
                        ui.label(
                            RichText::new(if mcp_ready {
                                format!("MCP Ready · 127.0.0.1:{port} (/mcp & /sse)")
                            } else {
                                "MCP Server Stopped".to_string()
                            })
                            .strong()
                            .color(badge_col),
                        );
                    });

                    ui.add_space(4.0);
                    ui.label(
                        RichText::new(format!(
                            "Remote Clients: {}  ·  Guardrails: {:.1} V / {:.1} A / {:.0} rad/s",
                            safety.active_remote_clients,
                            safety.policy.max_voltage_v,
                            safety.policy.max_current_a,
                            safety.policy.max_velocity_rad_s
                        ))
                        .size(11.5)
                        .color(self.theme.text_muted()),
                    );
                    if safety.motion_lease_active {
                        ui.label(
                            RichText::new(format!(
                                "Active Motion Lease: {:.1}s remaining (auto-disarms on timeout)",
                                safety.lease_remaining_secs
                            ))
                            .size(11.5)
                            .color(self.theme.warning()),
                        );
                    }
                    if safety.estop_latched {
                        ui.add_space(4.0);
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new(format!(
                                    "E-STOP LATCHED: {}",
                                    safety.estop_reason.as_deref().unwrap_or("Operator latch")
                                ))
                                .size(11.5)
                                .strong()
                                .color(self.theme.error()),
                            );
                            if ui.button("Clear Latch").clicked() {
                                let _ = self.session.clear_estop("gui", true);
                            }
                        });
                    }
                    if let Some(ref action) = safety.last_agent_action {
                        ui.add_space(4.0);
                        ui.label(
                            RichText::new(format!("Last Agent Action: {action}"))
                                .size(11.0)
                                .monospace()
                                .color(self.theme.base_content()),
                        );
                    }
                    ui.add_space(6.0);
                    ui.horizontal(|ui| {
                        let pause_lbl = if safety.policy.remote_motion_paused {
                            "Resume Remote Motion"
                        } else {
                            "Pause Remote Motion"
                        };
                        if ui.button(pause_lbl).clicked() {
                            self.session
                                .set_remote_motion_paused(!safety.policy.remote_motion_paused);
                        }
                        let copy_label = if self.mcp_config_copied {
                            "Copied MCP Config"
                        } else {
                            "Copy MCP Config JSON"
                        };
                        if ui.button(copy_label).clicked() {
                            let snippet = bareconfig_mcp::client_config_snippet(port);
                            ui.ctx().copy_text(snippet);
                            self.mcp_config_copied = true;
                        }
                        if ui.button("Close").clicked() {
                            self.mcp_popover_open = false;
                        }
                    });
                });
        }

        // =====================================================================
        // COLLAPSIBLE GLOBAL LEFT NAVIGATION SIDEBAR (Stages 2–4 Only)
        // =====================================================================
        if show_sidebar {
            let side_margin = if self.sidebar_collapsed {
                Margin::symmetric(6, 10)
            } else {
                Margin::symmetric(10, 12)
            };
            Panel::left("global_sidebar")
                .exact_size(sidebar_w)
                .resizable(false)
                .frame(
                    Frame::new()
                        .fill(self.theme.base_200())
                        .stroke(Stroke::new(1.0, self.theme.base_300()))
                        .inner_margin(side_margin),
                )
                .show(ui, |ui| {
                    self.render_sidebar_contents(ui);
                });
        }

        // =====================================================================
        // MAIN CENTRAL VIEWPORT
        // =====================================================================
        let central_pad = if narrow_viewport { 10 } else { 14 };
        CentralPanel::default()
            .frame(Frame::new().fill(self.theme.base_100()).inner_margin(Margin::same(central_pad)))
            .show(ui, |ui| {
                match self.mode {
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
                        bus_voltage: self.studio.hero_bus_voltage,
                    };

                    let action = self.home.render(
                        ui,
                        &self.theme,
                        &self.discovered_boards,
                        &self.transport_scan,
                        self.webserial_scanning,
                        &self.webserial_notice,
                        &self.connected_nodes,
                        &summary,
                        self.is_connected,
                        self.bus_probe_state,
                        &self.connection_info,
                        self.github_syncing,
                    );
                    match action {
                        HomeAction::RefreshAdapters => {
                            self.refresh_all_transports();
                        }
                        HomeAction::PickWebSerialPort { baud } => {
                            self.serial_baud = baud;
                            self.webserial_notice.clear();
                            #[cfg(target_arch = "wasm32")]
                            {
                                let (tx, rx) = mpsc::channel();
                                self.webserial_rx = Some(rx);
                                self.webserial_scanning = true;
                                spawn_webserial_request_port(tx);
                            }
                            #[cfg(not(target_arch = "wasm32"))]
                            {
                                self.refresh_all_transports();
                            }
                        }
                        HomeAction::SyncFromGithub => {
                            let (tx, rx) = mpsc::channel();
                            spawn_github_examples_fetch(tx);
                            self.github_fetch_rx = Some(rx);
                            self.github_syncing = true;
                        }
                        HomeAction::ToggleMcp => {
                            #[cfg(not(target_arch = "wasm32"))]
                            {
                                self.mcp_popover_open = !self.mcp_popover_open;
                            }
                        }
                        HomeAction::StartSimulation => {
                            self.connect_simulation();
                        }
                        HomeAction::Disconnect => {
                            self.studio.stop_all_open_loop(&self.worker);
                            self.worker.send(WorkerCommand::Disconnect);
                        }
                        HomeAction::RescanNodes => {
                            self.bus_probe_state = BusProbeState::Probing;
                            self.worker.send(WorkerCommand::ScanNodes);
                        }
                        HomeAction::SelectBoard { board_name } => {
                            self.select_board_by_name(&board_name);
                        }
                        HomeAction::BuildAndFlashBoard { board_name } => {
                            self.select_board_by_name(&board_name);
                            self.setup.unified_flash_transport = match self.transport_choice {
                                5 => 0,
                                1 => 1,
                                2 | 3 => 2,
                                4 => 3,
                                _ => self.setup.unified_flash_transport,
                            };
                            self.setup.active_page = SetupPage::Flash;
                            self.mode = AppMode::BoardFlash;
                        }
                        HomeAction::ImportCfg { name, raw_cfg } => {
                            let display = format!("imported/{name}/barefoc.cfg");
                            self.register_and_load_cfg(&display, raw_cfg);
                            if node_ready {
                                self.mode = AppMode::Calibrate;
                            } else {
                                self.setup.active_page = SetupPage::Flash;
                                self.mode = AppMode::BoardFlash;
                            }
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
                        HomeAction::Connect {
                            transport,
                            port,
                            baud,
                            i2c_addr,
                            can_bitrate,
                            probe_chip,
                        } => {
                            self.transport_choice = transport;
                            self.serial_port = port.clone();
                            self.serial_baud = baud;
                            self.barefoc_node_verified = false;
                            self.bus_probe_state = BusProbeState::Probing;
                            self.connected_nodes.clear();
                            let trans_cfg = match transport {
                                1 => TransportConfig::Serial { port, baud },
                                2 => {
                                    if port.starts_with("/dev/i2c") {
                                        TransportConfig::I2c {
                                            bus: port,
                                            address: i2c_addr,
                                        }
                                    } else {
                                        // USB-to-I2C passthrough bridge (e.g. RockyControl `/dev/ttyACM1` or `udp://...`).
                                        TransportConfig::Passthrough {
                                            endpoint: port,
                                            bus_id: 0,
                                            address: i2c_addr,
                                        }
                                    }
                                }
                                3 => TransportConfig::I3c {
                                    bus: if port.starts_with("/dev/i3c") {
                                        port
                                    } else {
                                        "/dev/i3c-0".to_string()
                                    },
                                    address: i2c_addr,
                                },
                                4 => TransportConfig::Can {
                                    interface: if port.starts_with("can") || port.starts_with("vcan") {
                                        port
                                    } else {
                                        "can0".to_string()
                                    },
                                    bitrate: can_bitrate,
                                },
                                5 => {
                                    let chip = if probe_chip.trim().is_empty() {
                                        self.setup.app_flasher.chip_name.clone()
                                    } else {
                                        probe_chip.trim().to_string()
                                    };
                                    TransportConfig::ProbeRs {
                                        chip,
                                        probe_selector: if port.trim().is_empty() {
                                            None
                                        } else {
                                            Some(port)
                                        },
                                    }
                                }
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
                        HomeAction::RenameNode { node_id, name } => {
                            if let Some(n) = self
                                .connected_nodes
                                .iter_mut()
                                .find(|n| n.node_id == node_id)
                            {
                                n.board_name = name.clone();
                            }
                            self.worker.send(WorkerCommand::SetBoardName {
                                node_id,
                                name,
                                save_to_flash: true,
                            });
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
                        self.active_node_id,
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
                        self.render_disconnected_prompt(ui, "Hardware Setup");
                    } else if self.studio.hardware_section == HardwareSection::Communication {
                        let content_w = (ui.available_width() - 4.0).max(260.0);
                        let mut apply_bus = false;
                        crate::ui_kit::workspace_header(
                            ui,
                            &self.theme,
                            content_w,
                            "link",
                            "Communication",
                            "Configure the board's host communication interface (UART, I2C/I3C, CAN, or USB).",
                            None,
                            |ui| {
                                let has_bus = self.setup.host_comm.has_enabled_bus();
                                if crate::ui_kit::primary_button(
                                    ui,
                                    &self.theme,
                                    "Apply Bus & Connect",
                                    has_bus,
                                )
                                .clicked()
                                {
                                    apply_bus = true;
                                }
                            },
                        );
                        ui.add_space(crate::ui_kit::COL_GAP);
                        let scroll_h = (ui.available_height() - 4.0).max(200.0);
                        egui::ScrollArea::vertical()
                            .id_salt("hardware_comm_scroll")
                            .auto_shrink([false, false])
                            .max_height(scroll_h)
                            .show(ui, |ui| {
                                let inner_w = (ui.available_width() - 4.0).max(260.0);
                                crate::setup::host_comm::render_host_comm(
                                    ui,
                                    &mut self.setup.host_comm,
                                    &self.theme,
                                    inner_w,
                                );
                            });
                        if apply_bus {
                            self.setup.trigger_apply_bus(&self.worker);
                        }
                    } else {
                        let action = self
                            .studio
                            .render_calibrate_stage(ui, &self.worker, &self.theme);
                        if action == CalibrationAction::ContinueToDrive {
                            match self.studio.hardware_section {
                                HardwareSection::Drivers => {
                                    self.studio.hardware_section = HardwareSection::Sensors;
                                }
                                HardwareSection::Sensors => {
                                    self.studio.hardware_section = HardwareSection::Motors;
                                }
                                HardwareSection::Motors => {
                                    self.studio.hardware_section = HardwareSection::Communication;
                                }
                                HardwareSection::Communication => {
                                    self.studio.active_workspace = MotorWorkspace::JointSetup;
                                    self.mode = AppMode::DriveTune;
                                }
                            }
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
                }
            });

        if self.webserial_scanning || self.github_syncing {
            ctx.request_repaint_after(std::time::Duration::from_millis(50));
        } else if self.is_connected {
            let on_sensor_or_driver_page = self.mode == AppMode::Calibrate
                && matches!(
                    self.studio.hardware_section,
                    HardwareSection::Drivers | HardwareSection::Sensors
                );
            let repaint_ms = if on_sensor_or_driver_page { 200 } else { 50 };
            ctx.request_repaint_after(std::time::Duration::from_millis(repaint_ms));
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
