//! Stage 1: Full-Width Home Dashboard for bareConfig Workbench.
//!
//! Focused, hardware-first connection hub (no sidebar):
//! - Clean Home Header with live connection state, active profile metadata, compact Offline Simulation toggle, and Board Library modal button
//! - Full-width Connect Physical Hardware workspace with Refresh All Transports, expandable per-transport status/device lists, inline manual endpoints, and browser WebSerial picker
//! - Dynamic Connected Hardware section (revealed once connected) with node telemetry & Configure / Flash / Drive actions

use egui::{Align, Color32, CornerRadius, Frame, Key, Layout, Margin, Order, RichText, Sense, Stroke, Ui, Vec2};
use bareconfig_core::bsp::discovery::DiscoveredBoard;
use bareconfig_core::bsp::schema::parse_barefoc_cfg;
use bareconfig_core::engine::transports::{
    AdapterKind, TransportAvailability, TransportProbeEntry, TransportScanReport,
};
use bareconfig_core::engine::worker::DiscoveredNode;
use crate::icons;
use crate::theme::ThemeMode;
use crate::ui_kit;

/// Post-connection bus probe lifecycle distinguishing probing, detected BareFOC nodes, and blank boards.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum BusProbeState {
    #[default]
    Idle,
    Probing,
    BarefocReady,
    NoFirmwareDetected,
}

/// Dynamic hardware summary rendered on the Home Dashboard & Connected Hardware cards.
pub struct HomeDashboardSummary<'a> {
    pub board_name: &'a str,
    pub mcu: &'a str,
    pub motor_count: usize,
    pub enabled_motor_count: usize,
    pub aligned_motor_count: usize,
    pub sensor_count: usize,
    pub joint_count: usize,
    pub bus_voltage: f32,
}

pub enum HomeAction {
    None,
    RefreshAdapters,
    PickWebSerialPort {
        baud: u32,
    },
    SyncFromGithub,
    ToggleMcp,
    StartSimulation,
    Disconnect,
    RescanNodes,
    Connect {
        transport: usize,
        port: String,
        baud: u32,
        i2c_addr: u8,
        can_bitrate: u32,
        probe_chip: String,
    },
    SelectBoard {
        board_name: String,
    },
    BuildAndFlashBoard {
        board_name: String,
    },
    ImportCfg {
        name: String,
        raw_cfg: String,
    },
    OpenBarefocProject {
        cfg_path: String,
    },
    OpenBarebootTarget {
        cfg_path: String,
    },
    OpenBoardCfg {
        cfg_path: Option<String>,
        raw_cfg: Option<String>,
        board_name: String,
    },
    LaunchSetup {
        board_id: Option<String>,
    },
    LaunchCalibrate {
        node_id: u8,
    },
    LaunchJoints,
    LaunchStudio {
        node_id: u8,
    },
    RenameNode {
        node_id: u8,
        name: String,
    },
    NewProject {
        is_bareboot: bool,
        name: String,
        chip: String,
        starter_cfg: String,
    },
}

pub struct HomeState {
    // Per-transport connection settings (inline inside each expandable transport row)
    pub selected_port: String,
    pub selected_baud: u32,
    pub i2c_bus: String,
    pub i2c_addr: u8,
    pub i3c_bus: String,
    pub i3c_addr: u8,
    pub can_interface: String,
    pub can_bitrate: u32,
    pub probe_chip: String,
    pub probe_selector: String,
    pub wifi_endpoint: String,
    pub passthrough_bus_id: u8,
    pub passthrough_baud: u32,

    /// Expansion state for `[Serial, I2C, I3C, CAN, ProbeRs]` inside the Other Transports drawer.
    pub expanded_transports: [bool; 6],
    /// Collapsed by default so unavailable or empty transports stay tucked out of sight.
    pub show_other_transports: bool,
    /// Collapsed by default so browser WebSerial isn't cluttered with Linux `/dev/tty*` inputs.
    pub show_manual_serial: bool,
    /// Tentative board preset selected inside the inline blank-board provisioning card.
    pub blank_board_choice: String,

    // On-demand Board Library Modal (opened from Home header button)
    pub board_library_modal_open: bool,

    // Custom Board Wizard
    pub new_project_modal_open: bool,
    pub new_project_is_bareboot: bool,
    pub new_project_name: String,
    pub new_project_chip: String,
    pub new_project_motor_count: usize,
    pub new_project_driver: String,
    pub new_project_sensor: String,
    pub new_project_bus: String,
    /// Static 7-bit BareBoot I2C address (`0x08..=0x77`) written to the `BBADDR01` slot.
    pub new_project_static_addr: u8,

    // Import / Paste .cfg Modal (Any-Board Support)
    pub import_cfg_modal_open: bool,
    pub import_cfg_text: String,
    pub import_cfg_error: String,

    // Inline human-readable node rename state
    pub editing_node: Option<u8>,
    pub editing_node_name: String,

    /// Periodic OS-only port/adapter auto-refresh toggle (every 3.0 s on Home page).
    pub auto_refresh: bool,
}

impl Default for HomeState {
    fn default() -> Self {
        Self {
            selected_port: "/dev/ttyACM0".to_string(),
            selected_baud: 250_000,
            i2c_bus: "/dev/i2c-1".to_string(),
            i2c_addr: 0x40,
            i3c_bus: "/dev/i3c-0".to_string(),
            i3c_addr: 0x40,
            can_interface: "can0".to_string(),
            can_bitrate: 1_000_000,
            probe_chip: "STM32H503KBUx".to_string(),
            probe_selector: String::new(),
            wifi_endpoint: bareconfig_core::engine::transports::DEFAULT_WIFI_PASSTHROUGH_ENDPOINT.to_string(),
            passthrough_bus_id: 0x00,
            passthrough_baud: 1_000_000,
            expanded_transports: [true, false, false, false, false, false],
            show_other_transports: false,
            show_manual_serial: false,
            blank_board_choice: String::new(),

            board_library_modal_open: false,

            new_project_modal_open: false,
            new_project_is_bareboot: false,
            new_project_name: "my_custom_actuator".to_string(),
            new_project_chip: "stm32h503kbu6".to_string(),
            new_project_motor_count: 1,
            new_project_driver: "drv8311".to_string(),
            new_project_sensor: "mt6701_ssi".to_string(),
            new_project_bus: "uart".to_string(),
            new_project_static_addr: 0x20,

            import_cfg_modal_open: false,
            import_cfg_text: String::new(),
            import_cfg_error: String::new(),
            editing_node: None,
            editing_node_name: String::new(),
            auto_refresh: true,
        }
    }
}

impl HomeState {
    fn transport_slot_index(kind: AdapterKind) -> usize {
        match kind {
            AdapterKind::Serial => 0,
            AdapterKind::I2c => 1,
            AdapterKind::I3c => 2,
            AdapterKind::Can => 3,
            AdapterKind::ProbeRs => 4,
            AdapterKind::WifiUdp => 5,
        }
    }

    /// Auto-expands every transport that has detected devices or an active browser picker.
    pub fn sync_expanded_from_scan(&mut self, report: &TransportScanReport) {
        let mut any_ready = false;
        for entry in &report.entries {
            let slot = Self::transport_slot_index(entry.kind);
            if matches!(
                entry.availability,
                TransportAvailability::Ready | TransportAvailability::BrowserPickerReady
            ) {
                self.expanded_transports[slot] = true;
                any_ready = true;
            }
        }
        if !any_ready {
            self.expanded_transports[0] = true;
        }
    }

    /// Generates a valid starter `barefoc.cfg` (supporting 1–4 motors) or `bareboot.cfg`.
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
            let count = self.new_project_motor_count.clamp(1, 4);
            let pwm_sets = [
                ("PB5, PA9, PA8", "PB1, PB0, PA7", "PB15"),
                ("PC6, PC7, PC8", "PC0, PC1, PC2", "PC3"),
                ("PA0, PA1, PA2", "PA3, PA4, PA5", "PA6"),
                ("PD12, PD13, PD14", "PD0, PD1, PD2", "PD3"),
            ];
            let cs_pins = ["!PA11", "!PB12", "!PC13", "!PD4"];

            let mut out = format!(
                r#"[board]
name: {name}
description: Custom {count}-Motor BareFOC Board ({mcu})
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
"#
            );

            for i in 0..count {
                let (pwm, en, slp) = pwm_sets[i];
                let drv_section = if count == 1 {
                    "[motor_driver]".to_string()
                } else {
                    format!("[motor_driver m{i}]")
                };
                out.push_str(&format!(
                    "\n{drv_section}\ntype: {}\npwm_pin: {pwm}\nen_pin: {en}\nsleep_pin: {slp}\n",
                    self.new_project_driver
                ));
            }

            for i in 0..count {
                let sens_section = if count == 1 {
                    "[sensor motor]".to_string()
                } else {
                    format!("[sensor m{i}]")
                };
                let cs = cs_pins[i];
                out.push_str(&format!(
                    "\n{sens_section}\ntype: {}\nbus: SPI2\nclk_pin: PA12\ndata_pin: PA15\ncs_pin: {cs}\n",
                    self.new_project_sensor
                ));
            }
            out
        }
    }

    /// Renders the full-width Home Dashboard (no left sidebar).
    #[allow(clippy::too_many_arguments)]
    pub fn render(
        &mut self,
        ui: &mut Ui,
        theme: &ThemeMode,
        discovered_boards: &[DiscoveredBoard],
        transport_scan: &TransportScanReport,
        webserial_scanning: bool,
        webserial_notice: &str,
        connected_nodes: &[DiscoveredNode],
        summary: &HomeDashboardSummary<'_>,
        is_connected: bool,
        probe_state: BusProbeState,
        connection_info: &str,
        github_syncing: bool,
    ) -> HomeAction {
        let mut action = HomeAction::None;
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();
        let has_board = !summary.board_name.is_empty();

        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, |ui| {
                // Reserve slight breathing room so vertical scrollbar never causes right-edge clip
                let content_w = (ui.available_width() - 4.0).max(260.0);
                ui.set_max_width(content_w);
                ui.vertical(|ui| {
                    // Compact top-right utility row: Board Library, MCP, GitHub
                    let _ = has_board;
                    let _ = is_connected;
                    let _ = probe_state;
                    let _ = summary;
                    let _ = connection_info;
                    ui.allocate_ui_with_layout(
                        Vec2::new(content_w, 0.0),
                        Layout::right_to_left(Align::Center),
                        |ui| {
                            ui.spacing_mut().item_spacing.x = 6.0;
                            let gh_btn = icons::icon_button("github", 15.0, theme.base_content())
                                .fill(theme.base_200())
                                .stroke(Stroke::new(1.0, theme.base_300()))
                                .corner_radius(CornerRadius::same(6));
                            if ui
                                .add(gh_btn)
                                .on_hover_text("Open bareFOC/bareConfig on GitHub")
                                .clicked()
                            {
                                ui.ctx().open_url(egui::OpenUrl::new_tab(
                                    "https://github.com/bareFOC/bareConfig",
                                ));
                            }
                            #[cfg(not(target_arch = "wasm32"))]
                            {
                                if ui_kit::secondary_button(ui, theme, "MCP", true)
                                    .on_hover_text("Open MCP Server Settings")
                                    .clicked()
                                {
                                    action = HomeAction::ToggleMcp;
                                }
                            }
                            if ui_kit::secondary_button(
                                ui,
                                theme,
                                &format!("Board Library ({})", discovered_boards.len()),
                                true,
                            )
                            .on_hover_text("Browse board presets, import a .cfg, or create a custom board")
                            .clicked()
                            {
                                self.board_library_modal_open = true;
                            }
                        },
                    );
                    ui.add_space(16.0);

                    // ---------------------------------------------------------
                    // SECTION 1: READY-FIRST CONNECT PHYSICAL HARDWARE HUB
                    // ---------------------------------------------------------
                    if let Some(a) = self.render_hardware_hub(
                        ui,
                        theme,
                        transport_scan,
                        webserial_scanning,
                        webserial_notice,
                        content_w,
                    ) {
                        action = a;
                    }

                    // ---------------------------------------------------------
                    // SECTION 2: CONNECTED HARDWARE (Auto-detected OR Blank Board Provisioning)
                    // ---------------------------------------------------------
                    if is_connected {
                        ui.add_space(18.0);
                        if let Some(a) = self.render_connected_hardware_section(
                            ui,
                            theme,
                            discovered_boards,
                            connected_nodes,
                            summary,
                            probe_state,
                            connection_info,
                            content_w,
                        ) {
                            action = a;
                        }
                    }
                });
            });

        // On-demand Spacious Modals (with dimmed backdrop + Esc dismissal)
        if let Some(a) = self.render_board_library_modal(
            ui,
            theme,
            discovered_boards,
            summary.board_name,
            github_syncing,
        ) {
            action = a;
        }
        if let Some(a) = self.render_new_project_modal(ui, theme) {
            action = a;
        }
        if let Some(a) = self.render_import_cfg_modal(ui, theme) {
            action = a;
        }

        action
    }

    #[allow(clippy::too_many_arguments)]
    fn render_hardware_hub(
        &mut self,
        ui: &mut Ui,
        theme: &ThemeMode,
        transport_scan: &TransportScanReport,
        webserial_scanning: bool,
        webserial_notice: &str,
        outer_w: f32,
    ) -> Option<HomeAction> {
        let mut action = None;
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();
        let border = theme.base_300();
        let accent = theme.accent_barefoc();
        let success = theme.success();

        // Partition into Ready/Connectable transports upfront vs. Unavailable/Empty tucked away
        let ready_entries: Vec<&TransportProbeEntry> = transport_scan
            .entries
            .iter()
            .filter(|e| {
                matches!(
                    e.availability,
                    TransportAvailability::Ready | TransportAvailability::BrowserPickerReady
                )
            })
            .collect();
        let other_entries: Vec<&TransportProbeEntry> = transport_scan
            .entries
            .iter()
            .filter(|e| {
                !matches!(
                    e.availability,
                    TransportAvailability::Ready | TransportAvailability::BrowserPickerReady
                )
            })
            .collect();

        ui_kit::section_card(ui, theme, outer_w, |ui, inner_w| {
            // Top Header Row: Title + Concise Ready Summary + Auto toggle + Refresh
            let mut render_refresh = |ui: &mut Ui, action: &mut Option<HomeAction>| {
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 6.0;
                    let lbl = if webserial_scanning {
                        "Scanning..."
                    } else {
                        "Refresh"
                    };
                    if ui_kit::secondary_button(ui, theme, lbl, !webserial_scanning)
                        .on_hover_text("Scan USB Serial, I2C, I3C, SocketCAN, and SWD debug probes")
                        .clicked()
                    {
                        *action = Some(HomeAction::RefreshAdapters);
                    }
                    ui.checkbox(
                        &mut self.auto_refresh,
                        RichText::new("Auto").size(12.0).color(text_muted),
                    )
                    .on_hover_text(
                        "Automatically refresh OS port/adapter list every 3 s without disturbing active connections",
                    );
                });
            };

            let ready_summary = {
                let device_count = transport_scan.total_connectable_devices();
                if device_count > 0 {
                    format!(
                        "{device_count} physical device{} ready to connect",
                        if device_count == 1 { "" } else { "s" }
                    )
                } else if !ready_entries.is_empty() {
                    "USB Serial (WebSerial) is ready — select a port to connect".to_string()
                } else {
                    "No hardware detected yet — plug in a controller and click Refresh".to_string()
                }
            };
            let summary_col = if transport_scan.total_connectable_devices() > 0 {
                success
            } else {
                text_muted
            };

            if inner_w >= 540.0 {
                ui.horizontal(|ui| {
                    icons::render_icon(ui, "link", 19.0, accent);
                    ui.add_space(6.0);
                    ui.vertical(|ui| {
                        ui.label(
                            RichText::new("Connect Physical Hardware")
                                .size(16.0)
                                .strong()
                                .color(text_main),
                        );
                        ui.label(RichText::new(&ready_summary).size(12.0).color(summary_col));
                    });
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        render_refresh(ui, &mut action);
                    });
                });
            } else {
                ui.horizontal(|ui| {
                    icons::render_icon(ui, "link", 18.0, accent);
                    ui.add_space(4.0);
                    ui.label(
                        RichText::new("Connect Physical Hardware")
                            .size(15.5)
                            .strong()
                            .color(text_main),
                    );
                });
                ui.add_space(2.0);
                ui.label(RichText::new(&ready_summary).size(12.0).color(summary_col));
                ui.add_space(8.0);
                render_refresh(ui, &mut action);
            }

            ui.add_space(12.0);
            ui.separator();
            ui.add_space(12.0);

            // -----------------------------------------------------------------
            // 1. READY / CONNECTABLE TRANSPORTS (Primary Focus, Single Elevation)
            // -----------------------------------------------------------------
            if ready_entries.is_empty() {
                ui.label(
                    RichText::new("Connect a USB Serial controller, CAN/I2C adapter, or SWD debug probe, then click Refresh. For manual endpoints, expand Other transports below.")
                        .size(12.5)
                        .color(text_muted),
                );
            } else {
                for (idx, entry) in ready_entries.iter().enumerate() {
                    if idx > 0 {
                        ui.add_space(10.0);
                        ui.separator();
                        ui.add_space(10.0);
                    }

                    // Quiet transport heading + status
                    ui.horizontal_wrapped(|ui| {
                        ui.label(
                            RichText::new(entry.kind.title())
                                .size(13.5)
                                .strong()
                                .color(text_main),
                        );
                        let badge = match entry.availability {
                            TransportAvailability::Ready => format!(
                                "·  {} device{} detected",
                                entry.adapters.len(),
                                if entry.adapters.len() == 1 { "" } else { "s" }
                            ),
                            TransportAvailability::BrowserPickerReady => {
                                "·  Browser WebSerial ready".to_string()
                            }
                            _ => String::new(),
                        };
                        if !badge.is_empty() {
                            ui.label(
                                RichText::new(badge)
                                    .monospace()
                                    .size(11.5)
                                    .color(if entry.availability == TransportAvailability::Ready {
                                        success
                                    } else {
                                        accent
                                    }),
                            );
                        }
                    });
                    ui.add_space(8.0);

                    // Detected connectable device rows (1-click Connect)
                    for adapter in &entry.adapters {
                        Frame::new()
                            .fill(theme.base_100())
                            .stroke(Stroke::new(1.0, border))
                            .corner_radius(CornerRadius::same(6))
                            .inner_margin(Margin::symmetric(12, 9))
                            .show(ui, |ui| {
                                let dev_w = (inner_w - 26.0).max(160.0);
                                ui.set_width(dev_w);
                                ui.set_max_width(dev_w);

                                ui.horizontal_wrapped(|ui| {
                                    ui.label(
                                        RichText::new(&adapter.label)
                                            .size(13.0)
                                            .strong()
                                            .color(text_main),
                                    );
                                    ui.label(
                                        RichText::new(&adapter.path_or_id)
                                            .monospace()
                                            .size(11.5)
                                            .color(accent),
                                    );

                                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                        if ui_kit::primary_button(ui, theme, "Connect", true).clicked() {
                                            match adapter.kind {
                                                AdapterKind::Serial => {
                                                    self.selected_port = adapter.path_or_id.clone();
                                                }
                                                AdapterKind::I2c => {
                                                    self.i2c_bus = adapter.path_or_id.clone();
                                                }
                                                AdapterKind::I3c => {
                                                    self.i3c_bus = adapter.path_or_id.clone();
                                                }
                                                AdapterKind::Can => {
                                                    self.can_interface = adapter.path_or_id.clone();
                                                }
                                                AdapterKind::ProbeRs => {
                                                    self.probe_selector = adapter.path_or_id.clone();
                                                }
                                                AdapterKind::WifiUdp => {}
                                            }
                                            action = Some(HomeAction::Connect {
                                                transport: adapter.kind.transport_id(),
                                                port: adapter.path_or_id.clone(),
                                                baud: self.selected_baud,
                                                i2c_addr: if adapter.kind == AdapterKind::I3c {
                                                    self.i3c_addr
                                                } else {
                                                    self.i2c_addr
                                                },
                                                can_bitrate: self.can_bitrate,
                                                probe_chip: self.probe_chip.clone(),
                                            });
                                        }

                                        if adapter.kind == AdapterKind::Serial {
                                            ui.add_space(6.0);
                                            egui::ComboBox::from_id_salt(format!(
                                                "ready_dev_baud_{}",
                                                adapter.path_or_id
                                            ))
                                            .selected_text(format!("{} baud", self.selected_baud))
                                            .width(114.0)
                                            .show_ui(ui, |ui| {
                                                for b in [115_200, 250_000, 500_000, 921_600, 1_000_000, 2_000_000] {
                                                    ui.selectable_value(
                                                        &mut self.selected_baud,
                                                        b,
                                                        format!("{b} baud"),
                                                    );
                                                }
                                            });
                                        }
                                    });
                                });
                            });
                        ui.add_space(6.0);
                    }

                    // Browser WebSerial direct port picker CTA (clean, zero /dev/tty* clutter!)
                    if entry.kind == AdapterKind::Serial {
                        #[cfg(target_arch = "wasm32")]
                        {
                            ui.horizontal_wrapped(|ui| {
                                let pick_lbl = if entry.adapters.is_empty() {
                                    "Select USB Serial Port"
                                } else {
                                    "Add Another USB Serial Port"
                                };
                                let clicked = if entry.adapters.is_empty() {
                                    ui_kit::primary_button(ui, theme, pick_lbl, true).clicked()
                                } else {
                                    ui_kit::secondary_button(ui, theme, pick_lbl, true).clicked()
                                };
                                if clicked {
                                    action = Some(HomeAction::PickWebSerialPort {
                                        baud: self.selected_baud,
                                    });
                                }

                                egui::ComboBox::from_id_salt("home_webserial_baud")
                                    .selected_text(format!("{} baud", self.selected_baud))
                                    .width(118.0)
                                    .show_ui(ui, |ui| {
                                        for b in [115_200, 250_000, 500_000, 921_600, 1_000_000, 2_000_000] {
                                            ui.selectable_value(&mut self.selected_baud, b, format!("{b} baud"));
                                        }
                                    });

                                ui.add_space(6.0);
                                let manual_lbl = if self.show_manual_serial {
                                    "Hide manual port"
                                } else {
                                    "Manual port"
                                };
                                if ui
                                    .add(
                                        egui::Button::new(RichText::new(manual_lbl).size(11.5).color(text_muted))
                                            .fill(Color32::TRANSPARENT)
                                            .stroke(Stroke::NONE),
                                    )
                                    .clicked()
                                {
                                    self.show_manual_serial = !self.show_manual_serial;
                                }
                            });

                            if !webserial_notice.is_empty() {
                                ui.add_space(6.0);
                                ui.label(RichText::new(webserial_notice).size(11.5).color(warning));
                            }

                            if self.show_manual_serial {
                                ui.add_space(8.0);
                                if let Some(a) = self.render_manual_controls_for(ui, theme, AdapterKind::Serial) {
                                    action = Some(a);
                                }
                            }
                        }
                        #[cfg(not(target_arch = "wasm32"))]
                        {
                            let _ = webserial_notice;
                            let manual_lbl = if self.show_manual_serial {
                                "Hide manual serial path"
                            } else {
                                "Enter port manually"
                            };
                            if ui
                                .add(
                                    egui::Button::new(RichText::new(manual_lbl).size(11.5).color(text_muted))
                                        .fill(Color32::TRANSPARENT)
                                        .stroke(Stroke::NONE),
                                )
                                .clicked()
                            {
                                self.show_manual_serial = !self.show_manual_serial;
                            }
                            if self.show_manual_serial {
                                ui.add_space(6.0);
                                if let Some(a) = self.render_manual_controls_for(ui, theme, AdapterKind::Serial) {
                                    action = Some(a);
                                }
                            }
                        }
                    }
                }
            }

            // -----------------------------------------------------------------
            // 2. TUCKED-AWAY OTHER / UNAVAILABLE TRANSPORTS DISCLOSURE ROW
            // -----------------------------------------------------------------
            if !other_entries.is_empty() {
                ui.add_space(12.0);
                ui.separator();
                ui.add_space(8.0);

                let desktop_only_count = other_entries
                    .iter()
                    .filter(|e| e.availability == TransportAvailability::DesktopOnly)
                    .count();
                let other_names: Vec<&str> = other_entries.iter().map(|e| e.kind.title()).collect();
                let other_summary = if desktop_only_count == other_entries.len() {
                    format!(
                        "Other transports ({} desktop-only: {})",
                        other_entries.len(),
                        other_names.join(", ")
                    )
                } else {
                    format!(
                        "Other transports ({} with no devices · expand for manual setup)",
                        other_entries.len()
                    )
                };

                let chevron = if self.show_other_transports { "v" } else { ">" };
                let toggle_resp = ui
                    .horizontal(|ui| {
                        ui.label(
                            RichText::new(chevron)
                                .monospace()
                                .size(11.5)
                                .strong()
                                .color(text_muted),
                        );
                        ui.label(RichText::new(other_summary).size(12.0).color(text_muted));
                    })
                    .response
                    .interact(Sense::click());
                if toggle_resp.clicked() {
                    self.show_other_transports = !self.show_other_transports;
                }

                if self.show_other_transports {
                    ui.add_space(8.0);
                    for entry in other_entries {
                        if let Some(a) = self.render_other_transport_row(ui, theme, entry, inner_w) {
                            action = Some(a);
                        }
                        ui.add_space(6.0);
                    }
                }
            }
        });

        action
    }

    fn render_other_transport_row(
        &mut self,
        ui: &mut Ui,
        theme: &ThemeMode,
        entry: &TransportProbeEntry,
        parent_inner_w: f32,
    ) -> Option<HomeAction> {
        let mut action = None;
        let slot = Self::transport_slot_index(entry.kind);
        let expanded = self.expanded_transports[slot];
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();
        let border = theme.base_300();
        let warning = theme.warning();
        let desktop_only = entry.availability == TransportAvailability::DesktopOnly;

        let (status_label, status_col) = match entry.availability {
            TransportAvailability::NoDevices => ("No devices", text_muted),
            TransportAvailability::DesktopOnly => ("Desktop app only", text_muted),
            TransportAvailability::BrowserUnsupported => ("Unavailable in browser", warning),
            _ => ("", text_muted),
        };

        let row_w = (parent_inner_w - 24.0).max(180.0);
        Frame::new()
            .fill(theme.base_100())
            .stroke(Stroke::new(1.0, border))
            .corner_radius(CornerRadius::same(6))
            .inner_margin(Margin::symmetric(12, 9))
            .show(ui, |ui| {
                ui.set_width(row_w);
                ui.set_max_width(row_w);

                let resp = ui
                    .horizontal(|ui| {
                        if !desktop_only {
                            let ch = if expanded { "v" } else { ">" };
                            ui.label(RichText::new(ch).monospace().size(11.0).color(text_muted));
                        }
                        ui.label(
                            RichText::new(entry.kind.title())
                                .size(12.5)
                                .strong()
                                .color(if desktop_only { text_muted } else { text_main }),
                        );
                        if row_w >= 540.0 {
                            ui.label(
                                RichText::new(format!("·  {}", entry.kind.subtitle()))
                                    .size(11.0)
                                    .color(text_muted),
                            );
                        }
                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                            ui.label(
                                RichText::new(status_label)
                                    .monospace()
                                    .size(11.0)
                                    .color(status_col),
                            );
                        });
                    })
                    .response
                    .interact(Sense::click());

                if !desktop_only && resp.clicked() {
                    self.expanded_transports[slot] = !self.expanded_transports[slot];
                }

                if !desktop_only && self.expanded_transports[slot] {
                    ui.add_space(6.0);
                    ui.label(RichText::new(&entry.status_detail).size(11.5).color(text_muted));
                    ui.add_space(6.0);
                    if let Some(a) = self.render_manual_controls_for(ui, theme, entry.kind) {
                        action = Some(a);
                    }
                }
            });

        action
    }

    fn render_manual_controls_for(
        &mut self,
        ui: &mut Ui,
        theme: &ThemeMode,
        kind: AdapterKind,
    ) -> Option<HomeAction> {
        let mut action = None;
        let text_muted = theme.text_muted();

        match kind {
            AdapterKind::Serial => {
                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new("Port").size(12.0).color(text_muted));
                    ui.add(egui::TextEdit::singleline(&mut self.selected_port).desired_width(165.0));
                    egui::ComboBox::from_id_salt("home_serial_manual_baud")
                        .selected_text(format!("{} baud", self.selected_baud))
                        .width(114.0)
                        .show_ui(ui, |ui| {
                            for b in [115_200, 250_000, 500_000, 921_600, 1_000_000, 2_000_000] {
                                ui.selectable_value(&mut self.selected_baud, b, format!("{b} baud"));
                            }
                        });
                    if ui_kit::compact_button(ui, theme, "Connect", false).clicked() {
                        action = Some(HomeAction::Connect {
                            transport: 1,
                            port: self.selected_port.clone(),
                            baud: self.selected_baud,
                            i2c_addr: self.i2c_addr,
                            can_bitrate: self.can_bitrate,
                            probe_chip: self.probe_chip.clone(),
                        });
                    }
                });
            }
            AdapterKind::I2c => {
                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new("Bus").size(12.0).color(text_muted));
                    ui.add(egui::TextEdit::singleline(&mut self.i2c_bus).desired_width(130.0));
                    ui.label(RichText::new("Addr").size(12.0).color(text_muted));
                    let mut addr = self.i2c_addr as i32;
                    if ui
                        .add(
                            egui::DragValue::new(&mut addr)
                                .range(0x08..=0x77)
                                .hexadecimal(2, false, true),
                        )
                        .changed()
                    {
                        self.i2c_addr = addr as u8;
                    }
                    if ui_kit::compact_button(ui, theme, "Connect", false).clicked() {
                        action = Some(HomeAction::Connect {
                            transport: 2,
                            port: self.i2c_bus.clone(),
                            baud: self.selected_baud,
                            i2c_addr: self.i2c_addr,
                            can_bitrate: self.can_bitrate,
                            probe_chip: self.probe_chip.clone(),
                        });
                    }
                });
            }
            AdapterKind::I3c => {
                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new("Bus").size(12.0).color(text_muted));
                    ui.add(egui::TextEdit::singleline(&mut self.i3c_bus).desired_width(130.0));
                    ui.label(RichText::new("Addr").size(12.0).color(text_muted));
                    let mut addr = self.i3c_addr as i32;
                    if ui
                        .add(
                            egui::DragValue::new(&mut addr)
                                .range(0x08..=0x77)
                                .hexadecimal(2, false, true),
                        )
                        .changed()
                    {
                        self.i3c_addr = addr as u8;
                    }
                    if ui_kit::compact_button(ui, theme, "Connect", false).clicked() {
                        action = Some(HomeAction::Connect {
                            transport: 3,
                            port: self.i3c_bus.clone(),
                            baud: self.selected_baud,
                            i2c_addr: self.i3c_addr,
                            can_bitrate: self.can_bitrate,
                            probe_chip: self.probe_chip.clone(),
                        });
                    }
                });
            }
            AdapterKind::Can => {
                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new("Interface").size(12.0).color(text_muted));
                    ui.add(egui::TextEdit::singleline(&mut self.can_interface).desired_width(110.0));
                    egui::ComboBox::from_id_salt("home_can_bitrate")
                        .selected_text(format!("{} kbps", self.can_bitrate / 1000))
                        .width(104.0)
                        .show_ui(ui, |ui| {
                            for br in [250_000u32, 500_000, 1_000_000, 2_000_000] {
                                ui.selectable_value(&mut self.can_bitrate, br, format!("{} kbps", br / 1000));
                            }
                        });
                    if ui_kit::compact_button(ui, theme, "Connect", false).clicked() {
                        action = Some(HomeAction::Connect {
                            transport: 4,
                            port: self.can_interface.clone(),
                            baud: self.selected_baud,
                            i2c_addr: self.i2c_addr,
                            can_bitrate: self.can_bitrate,
                            probe_chip: self.probe_chip.clone(),
                        });
                    }
                });
            }
            AdapterKind::ProbeRs => {
                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new("Chip").size(12.0).color(text_muted));
                    ui.add(egui::TextEdit::singleline(&mut self.probe_chip).desired_width(135.0));
                    ui.label(RichText::new("Selector").size(12.0).color(text_muted));
                    ui.add(
                        egui::TextEdit::singleline(&mut self.probe_selector)
                            .hint_text("auto (optional)")
                            .desired_width(135.0),
                    );
                    if ui_kit::compact_button(ui, theme, "Connect", false).clicked() {
                        action = Some(HomeAction::Connect {
                            transport: 5,
                            port: self.probe_selector.clone(),
                            baud: self.selected_baud,
                            i2c_addr: self.i2c_addr,
                            can_bitrate: self.can_bitrate,
                            probe_chip: self.probe_chip.clone(),
                        });
                    }
                });
            }
            AdapterKind::WifiUdp => {
                let is_uart_bus = (0x10..=0x1F).contains(&self.passthrough_bus_id);
                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new("Endpoint").size(12.0).color(text_muted));
                    ui.add(
                        egui::TextEdit::singleline(&mut self.wifi_endpoint)
                            .hint_text(bareconfig_core::engine::transports::DEFAULT_WIFI_PASSTHROUGH_ENDPOINT)
                            .desired_width(185.0),
                    );
                    ui.label(RichText::new("Bus").size(12.0).color(text_muted));
                    let bus_label = match self.passthrough_bus_id {
                        0x00 => "I2C0 (0x00)",
                        0x10 => "UART0 (0x10)",
                        0x11 => "RS-485 (0x11)",
                        0x12 => "Single-Wire (0x12)",
                        _ => "Custom",
                    };
                    egui::ComboBox::from_id_salt("home_wifi_passthrough_bus")
                        .selected_text(bus_label)
                        .width(132.0)
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut self.passthrough_bus_id, 0x00, "I2C0 (0x00)");
                            ui.selectable_value(&mut self.passthrough_bus_id, 0x10, "UART0 (0x10)");
                            ui.selectable_value(&mut self.passthrough_bus_id, 0x11, "RS-485 (0x11)");
                            ui.selectable_value(&mut self.passthrough_bus_id, 0x12, "Single-Wire (0x12)");
                        });
                    if is_uart_bus {
                        egui::ComboBox::from_id_salt("home_wifi_passthrough_baud")
                            .selected_text(format!("{} baud", self.passthrough_baud))
                            .width(114.0)
                            .show_ui(ui, |ui| {
                                for b in [115_200u32, 250_000, 500_000, 1_000_000, 2_000_000] {
                                    ui.selectable_value(&mut self.passthrough_baud, b, format!("{b} baud"));
                                }
                            });
                    }
                    if ui_kit::compact_button(ui, theme, "Connect", false).clicked() {
                        action = Some(HomeAction::Connect {
                            transport: 6,
                            port: self.wifi_endpoint.clone(),
                            baud: if is_uart_bus {
                                self.passthrough_baud
                            } else {
                                self.selected_baud
                            },
                            i2c_addr: self.i2c_addr,
                            can_bitrate: self.can_bitrate,
                            probe_chip: self.probe_chip.clone(),
                        });
                    }
                });
            }
        }

        action
    }

    #[allow(clippy::too_many_arguments)]
    fn render_connected_hardware_section(
        &mut self,
        ui: &mut Ui,
        theme: &ThemeMode,
        discovered_boards: &[DiscoveredBoard],
        connected_nodes: &[DiscoveredNode],
        summary: &HomeDashboardSummary<'_>,
        probe_state: BusProbeState,
        connection_info: &str,
        avail_w: f32,
    ) -> Option<HomeAction> {
        let mut action = None;
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();
        let accent = theme.accent_barefoc();
        let success = theme.success();
        let warning = theme.warning();

        // Section Header Row
        ui.horizontal_wrapped(|ui| {
            icons::render_icon(
                ui,
                "server",
                18.0,
                if probe_state == BusProbeState::BarefocReady {
                    success
                } else {
                    warning
                },
            );
            ui.add_space(4.0);
            ui.label(
                RichText::new("Connected Hardware")
                    .size(16.0)
                    .strong()
                    .color(text_main),
            );

            let (state_txt, state_col) = match probe_state {
                BusProbeState::BarefocReady => {
                    let count = connected_nodes.len().max(1);
                    (
                        format!(
                            "·  {count} controller{} detected",
                            if count == 1 { "" } else { "s" }
                        ),
                        success,
                    )
                }
                BusProbeState::NoFirmwareDetected => (
                    "·  New / unflashed board (no BareFOC firmware)".to_string(),
                    warning,
                ),
                BusProbeState::Probing | BusProbeState::Idle => {
                    (format!("·  Probing {connection_info}..."), warning)
                }
            };
            ui.label(RichText::new(state_txt).monospace().size(11.5).color(state_col));

            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                if ui_kit::secondary_button(ui, theme, "Rescan Bus", true).clicked() {
                    action = Some(HomeAction::RescanNodes);
                }
            });
        });

        ui.add_space(10.0);

        // ---------------------------------------------------------------------
        // CASE A: PROBING LINK
        // ---------------------------------------------------------------------
        if matches!(probe_state, BusProbeState::Probing | BusProbeState::Idle) {
            ui_kit::section_card(ui, theme, avail_w, |ui, _| {
                ui.label(
                    RichText::new(format!("Probing {connection_info} for BareFOC firmware..."))
                        .size(14.0)
                        .strong()
                        .color(warning),
                );
                ui.add_space(4.0);
                ui.label(
                    RichText::new("Checking for responding controller nodes. If this is a brand-new board without firmware, board selection and flash options will appear automatically.")
                        .size(12.0)
                        .color(text_muted),
                );
            });
            return action;
        }

        // ---------------------------------------------------------------------
        // CASE B: BRAND-NEW / UNFLASHED BOARD -> INLINE CHOOSE CONFIG & FLASH
        // ---------------------------------------------------------------------
        if probe_state == BusProbeState::NoFirmwareDetected {
            // Ensure a valid initial selection in the inline picker
            if self.blank_board_choice.is_empty()
                || !discovered_boards
                    .iter()
                    .any(|b| b.config.board.name == self.blank_board_choice)
            {
                if let Some(first) = discovered_boards.first() {
                    self.blank_board_choice = first.config.board.name.clone();
                }
            }

            let selected_entry = discovered_boards
                .iter()
                .find(|b| b.config.board.name == self.blank_board_choice)
                .cloned();

            ui_kit::section_card(ui, theme, avail_w, |ui, _| {
                ui.horizontal_wrapped(|ui| {
                    icons::render_icon(ui, "bolt", 18.0, warning);
                    ui.add_space(4.0);
                    ui.label(
                        RichText::new("New / Unflashed Board Detected")
                            .size(15.0)
                            .strong()
                            .color(text_main),
                    );
                    ui.label(
                        RichText::new(format!("·  {connection_info}"))
                            .monospace()
                            .size(11.5)
                            .color(accent),
                    );
                });
                ui.add_space(4.0);
                ui.label(
                    RichText::new("No BareFOC firmware responded on this connection. Choose a board configuration below to build and flash firmware onto this board.")
                        .size(12.5)
                        .color(text_muted),
                );

                ui.add_space(12.0);
                ui.separator();
                ui.add_space(12.0);

                // Inline Board Config Picker Row
                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new("Board Config").size(12.5).strong().color(text_main));
                    egui::ComboBox::from_id_salt("inline_blank_board_picker")
                        .selected_text(if self.blank_board_choice.is_empty() {
                            "Choose a board...".to_string()
                        } else {
                            self.blank_board_choice.clone()
                        })
                        .width(220.0)
                        .show_ui(ui, |ui| {
                            for entry in discovered_boards {
                                let name = &entry.config.board.name;
                                let motors: usize = entry
                                    .config
                                    .motor_driver_slots()
                                    .iter()
                                    .map(|(_, md)| md.channel_count().max(1))
                                    .sum::<usize>()
                                    .max(1);
                                let sensors = entry.config.sensor.len().max(1);
                                let lbl = format!(
                                    "{name} ({} · {motors}M/{sensors}S)",
                                    entry.config.board.mcu
                                );
                                ui.selectable_value(&mut self.blank_board_choice, name.clone(), lbl);
                            }
                        });

                    if ui_kit::secondary_button(ui, theme, "Import .cfg", true).clicked() {
                        self.import_cfg_modal_open = true;
                        self.import_cfg_error.clear();
                    }
                    if ui_kit::secondary_button(ui, theme, "+ Custom Board", true).clicked() {
                        self.new_project_modal_open = true;
                    }
                });

                // Concise 1-line hardware spec preview for the selected preset
                if let Some(entry) = &selected_entry {
                    let motors: usize = entry
                        .config
                        .motor_driver_slots()
                        .iter()
                        .map(|(_, md)| md.channel_count().max(1))
                        .sum::<usize>()
                        .max(1);
                    let sensors = entry.config.sensor.len().max(1);
                    let bus = entry
                        .config
                        .communication
                        .values()
                        .next()
                        .map(|c| c.protocol.to_ascii_uppercase())
                        .unwrap_or_else(|| "UART".to_string());
                    ui.add_space(8.0);
                    ui.label(
                        RichText::new(format!(
                            "Selected: {}  ·  MCU {}  ·  {} KB Flash  ·  {}M / {}S  ·  Host Bus {}",
                            entry.config.board.name,
                            entry.config.board.mcu,
                            entry.config.memory.flash_size / 1024,
                            motors,
                            sensors,
                            bus
                        ))
                        .monospace()
                        .size(11.5)
                        .color(text_muted),
                    );
                }

                ui.add_space(12.0);
                ui.horizontal_wrapped(|ui| {
                    let can_flash = !self.blank_board_choice.is_empty();
                    if ui_kit::primary_button(ui, theme, "Build & Flash Firmware", can_flash).clicked() {
                        action = Some(HomeAction::BuildAndFlashBoard {
                            board_name: self.blank_board_choice.clone(),
                        });
                    }
                    if let Some(entry) = selected_entry {
                        if ui_kit::secondary_button(ui, theme, "Inspect / Edit .cfg First", true).clicked() {
                            action = Some(HomeAction::OpenBoardCfg {
                                cfg_path: entry.path.map(|p| p.to_string_lossy().to_string()),
                                raw_cfg: entry.raw_cfg,
                                board_name: entry.config.board.name,
                            });
                        }
                    }
                });
            });

            return action;
        }

        // ---------------------------------------------------------------------
        // CASE C: VERIFIED BAREFOC CONTROLLER(S) DETECTED
        // ---------------------------------------------------------------------
        let fallback_nodes = [DiscoveredNode {
            node_id: 1,
            model_number: 0x0100,
            fw_version: 1,
            uid: [0u8; 12],
            board_name: String::new(),
        }];
        let nodes: &[DiscoveredNode] = if connected_nodes.is_empty() {
            &fallback_nodes
        } else {
            connected_nodes
        };

        let board_name = if summary.board_name.is_empty() {
            "BareFOC Controller"
        } else {
            summary.board_name
        };

        for node in nodes {
            ui_kit::section_card(ui, theme, avail_w, |ui, card_inner_w| {
                let mut render_node_info = |ui: &mut Ui, action: &mut Option<HomeAction>| {
                    let is_hex_bus = {
                        let lower = connection_info.to_ascii_lowercase();
                        lower.contains("i2c")
                            || lower.contains("i3c")
                            || lower.contains("passthrough")
                            || lower.contains("can")
                    };
                    let addr_label = if is_hex_bus {
                        format!("0x{:02X}", node.node_id)
                    } else {
                        format!("{}", node.node_id)
                    };
                    let human_name = node.display_name(is_hex_bus);
                    let is_editing = self.editing_node == Some(node.node_id);

                    ui.horizontal_wrapped(|ui| {
                        if is_editing {
                            ui.add(
                                egui::TextEdit::singleline(&mut self.editing_node_name)
                                    .desired_width(150.0)
                                    .hint_text("e.g. Left Knee"),
                            );
                            if ui_kit::primary_button(ui, theme, "Save", true).clicked() {
                                let trimmed = self.editing_node_name.trim().to_string();
                                if !trimmed.is_empty() {
                                    *action = Some(HomeAction::RenameNode {
                                        node_id: node.node_id,
                                        name: trimmed,
                                    });
                                }
                                self.editing_node = None;
                            }
                            if ui_kit::secondary_button(ui, theme, "Cancel", true).clicked() {
                                self.editing_node = None;
                            }
                        } else {
                            ui.label(
                                RichText::new(&human_name)
                                    .size(15.5)
                                    .strong()
                                    .color(text_main),
                            );
                            if ui
                                .add(
                                    egui::Button::new(
                                        RichText::new("Rename").size(10.5).color(text_muted),
                                    )
                                    .fill(Color32::TRANSPARENT)
                                    .stroke(Stroke::new(1.0, theme.base_300()))
                                    .corner_radius(CornerRadius::same(4)),
                                )
                                .on_hover_text("Set a custom name stored on this board")
                                .clicked()
                            {
                                self.editing_node = Some(node.node_id);
                                self.editing_node_name = node.board_name.clone();
                            }
                        }
                    });
                    // Secondary technical details kept smaller and muted.
                    ui.label(
                        RichText::new(format!("{addr_label}  ·  {board_name}  ·  {}", summary.mcu))
                            .monospace()
                            .size(10.5)
                            .color(text_muted),
                    );
                    ui.add_space(3.0);
                    let status_text = if summary.enabled_motor_count > 0
                        && summary.aligned_motor_count >= summary.enabled_motor_count
                    {
                        "Ready"
                    } else {
                        "Needs Calibration"
                    };
                    let status_col = if status_text == "Ready" {
                        theme.success()
                    } else {
                        warning
                    };
                    ui.horizontal_wrapped(|ui| {
                        ui.label(
                            RichText::new(format!(
                                "{:.1} V  ·  {} Motor{}",
                                summary.bus_voltage,
                                summary.motor_count,
                                if summary.motor_count == 1 { "" } else { "s" },
                            ))
                            .size(11.5)
                            .color(accent),
                        );
                        ui.label(RichText::new("·").size(11.5).color(text_muted));
                        ui.label(RichText::new(status_text).size(11.5).strong().color(status_col));
                    });
                };

                if card_inner_w >= 720.0 {
                    let info_w = (card_inner_w - 290.0).max(200.0);
                    ui.horizontal(|ui| {
                        ui.allocate_ui_with_layout(
                            Vec2::new(info_w, 0.0),
                            Layout::top_down(Align::LEFT),
                            |ui| {
                                ui.set_max_width(info_w);
                                render_node_info(ui, &mut action);
                            },
                        );
                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                            ui.spacing_mut().item_spacing.x = 8.0;
                            if ui_kit::primary_button(ui, theme, "Configure", true).clicked() {
                                action = Some(HomeAction::LaunchCalibrate {
                                    node_id: node.node_id,
                                });
                            }
                            if ui_kit::secondary_button(ui, theme, "Flash", true).clicked() {
                                action = Some(HomeAction::LaunchSetup { board_id: None });
                            }
                            if ui_kit::accent_button(ui, theme, "Drive", true).clicked() {
                                action = Some(HomeAction::LaunchStudio {
                                    node_id: node.node_id,
                                });
                            }
                        });
                    });
                } else {
                    render_node_info(ui, &mut action);
                    ui.add_space(10.0);
                    ui.horizontal_wrapped(|ui| {
                        if ui_kit::primary_button(ui, theme, "Configure", true).clicked() {
                            action = Some(HomeAction::LaunchCalibrate {
                                node_id: node.node_id,
                            });
                        }
                        if ui_kit::secondary_button(ui, theme, "Flash", true).clicked() {
                            action = Some(HomeAction::LaunchSetup { board_id: None });
                        }
                        if ui_kit::accent_button(ui, theme, "Drive", true).clicked() {
                            action = Some(HomeAction::LaunchStudio {
                                node_id: node.node_id,
                            });
                        }
                    });
                }
            });
            ui.add_space(8.0);
        }

        action
    }

    fn render_modal_backdrop(ctx: &egui::Context, id: &str) -> bool {
        let viewport = ctx.content_rect();
        let mut dismiss = ctx.input(|i| i.key_pressed(Key::Escape));
        egui::Area::new(egui::Id::new(id))
            .order(Order::Middle)
            .fixed_pos(viewport.min)
            .show(ctx, |ui| {
                let (rect, resp) = ui.allocate_exact_size(viewport.size(), Sense::click());
                ui.painter()
                    .rect_filled(rect, CornerRadius::ZERO, Color32::from_black_alpha(140));
                if resp.clicked() {
                    dismiss = true;
                }
            });
        dismiss
    }

    fn render_board_library_modal(
        &mut self,
        ui: &mut Ui,
        theme: &ThemeMode,
        discovered_boards: &[DiscoveredBoard],
        selected_board_name: &str,
        github_syncing: bool,
    ) -> Option<HomeAction> {
        if !self.board_library_modal_open {
            return None;
        }

        let mut action = None;
        let mut close_modal = Self::render_modal_backdrop(ui.ctx(), "board_library_backdrop");
        let bg_card = theme.base_200();
        let border_subtle = theme.base_300();
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();
        let accent_cyan = theme.accent_barefoc();

        let viewport = ui.ctx().content_rect();
        let modal_w = (viewport.width() * 0.88).clamp(320.0, 1140.0);
        let modal_h = (viewport.height() * 0.82).clamp(380.0, 740.0);
        let scroll_h = (modal_h - 134.0).max(200.0);

        egui::Window::new("Board Library")
            .order(Order::Foreground)
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
            .fixed_size(Vec2::new(modal_w, modal_h))
            .show(ui.ctx(), |ui| {
                let inner_w = (modal_w - 24.0).max(280.0);
                ui.set_width(inner_w);
                ui.set_max_width(inner_w);

                // Top Toolbar inside modal
                ui.horizontal_wrapped(|ui| {
                    let import_btn = egui::Button::new(
                        RichText::new("Import / Paste .cfg").size(12.5).strong().color(accent_cyan),
                    )
                    .fill(theme.base_100())
                    .stroke(Stroke::new(1.0, accent_cyan))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([142.0, 32.0], import_btn).clicked() {
                        self.import_cfg_error.clear();
                        self.board_library_modal_open = false;
                        self.import_cfg_modal_open = true;
                    }

                    let new_btn = egui::Button::new(
                        RichText::new("+ Custom Board").size(12.5).strong().color(text_main),
                    )
                    .fill(theme.base_100())
                    .stroke(Stroke::new(1.0, border_subtle))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([126.0, 32.0], new_btn).clicked() {
                        self.board_library_modal_open = false;
                        self.new_project_modal_open = true;
                    }

                    let sync_label = if github_syncing {
                        "Syncing GitHub..."
                    } else {
                        "Sync GitHub Presets"
                    };
                    let sync_btn = egui::Button::new(
                        RichText::new(sync_label).size(12.0).color(text_main),
                    )
                    .fill(bg_card)
                    .stroke(Stroke::new(1.0, border_subtle))
                    .corner_radius(CornerRadius::same(6));
                    if ui
                        .add_enabled_ui(!github_syncing, |ui| ui.add_sized([138.0, 32.0], sync_btn))
                        .inner
                        .clicked()
                    {
                        action = Some(HomeAction::SyncFromGithub);
                    }

                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        let close_btn = egui::Button::new(
                            RichText::new("Close").size(12.5).color(text_muted),
                        )
                        .fill(theme.base_100())
                        .stroke(Stroke::new(1.0, border_subtle))
                        .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([72.0, 32.0], close_btn).clicked() {
                            close_modal = true;
                        }
                    });
                });

                ui.add_space(6.0);
                ui.label(
                    RichText::new("Load any discovered board preset, import a custom `barefoc.cfg`, or generate a 1–4 motor configuration. The workbench adapts dynamically to its motor channels, sensors, and joints.")
                        .size(12.5)
                        .color(text_muted),
                );
                ui.add_space(10.0);
                ui.separator();
                ui.add_space(10.0);

                egui::ScrollArea::vertical()
                    .id_salt("board_library_modal_scroll")
                    .max_height(scroll_h)
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        let grid_w = (inner_w - 14.0).max(240.0);
                        ui.set_max_width(grid_w);

                        if discovered_boards.is_empty() {
                            ui.label(RichText::new("Loading board library...").size(13.0).color(text_muted));
                            return;
                        }

                        let spacing = 12.0;
                        let cols: usize = if grid_w >= 820.0 {
                            3
                        } else if grid_w >= 520.0 {
                            2
                        } else {
                            1
                        };
                        let card_w = ((grid_w - spacing * (cols.saturating_sub(1) as f32) - 2.0) / cols as f32)
                            .floor()
                            .max(220.0);
                        let card_inner = (card_w - 30.0).max(160.0);

                        for row in discovered_boards.chunks(cols) {
                            ui.horizontal_top(|ui| {
                                ui.spacing_mut().item_spacing.x = spacing;
                                for entry in row {
                                    let cfg = &entry.config;
                                    let is_selected = cfg.board.name == selected_board_name;
                                    let motor_count: usize = cfg
                                        .motor_driver_slots()
                                        .iter()
                                        .map(|(_, md)| md.channel_count().max(1))
                                        .sum::<usize>()
                                        .max(1);
                                    let sensor_count = cfg.sensor.len().max(1);
                                    let driver_str = cfg
                                        .motor_driver
                                        .values()
                                        .next()
                                        .map(|g| g.driver_type.as_str())
                                        .unwrap_or("none");
                                    let sensor_str = cfg
                                        .primary_sensor()
                                        .and_then(|(_, s)| s.sensor_type.as_deref().or(s.default.as_deref()))
                                        .unwrap_or("runtime");
                                    let path_str = entry
                                        .path
                                        .as_ref()
                                        .map(|p| p.to_string_lossy().to_string())
                                        .unwrap_or_default();

                                    ui.allocate_ui_with_layout(
                                        Vec2::new(card_w, 0.0),
                                        Layout::top_down(Align::LEFT),
                                        |ui| {
                                            ui.set_max_width(card_w);
                                            Frame::new()
                                                .fill(bg_card)
                                                .stroke(Stroke::new(
                                                    if is_selected { 1.5 } else { 1.0 },
                                                    if is_selected { theme.primary() } else { border_subtle },
                                                ))
                                                .corner_radius(CornerRadius::same(8))
                                                .inner_margin(Margin::same(14))
                                                .show(ui, |ui| {
                                                    ui.set_width(card_inner);
                                                    ui.set_max_width(card_inner);
                                                    ui.vertical(|ui| {
                                                        ui.horizontal(|ui| {
                                                            ui.label(
                                                                RichText::new(&cfg.board.name)
                                                                    .size(14.0)
                                                                    .strong()
                                                                    .color(text_main),
                                                            );
                                                            if is_selected {
                                                                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                                                    ui.label(
                                                                        RichText::new("Active")
                                                                            .monospace()
                                                                            .size(11.0)
                                                                            .strong()
                                                                            .color(theme.success()),
                                                                    );
                                                                });
                                                            }
                                                        });
                                                        ui.label(
                                                            RichText::new(&cfg.board.mcu)
                                                                .monospace()
                                                                .size(11.5)
                                                                .color(accent_cyan),
                                                        );
                                                        ui.add_space(5.0);
                                                        ui.label(
                                                            RichText::new(&cfg.board.description)
                                                                .size(12.0)
                                                                .color(text_muted),
                                                        );
                                                        ui.add_space(7.0);
                                                        ui.label(
                                                            RichText::new(format!(
                                                                "{motor_count}M / {sensor_count}S  ·  {driver_str}  ·  {sensor_str}  ·  Max {:.0}V",
                                                                cfg.safety.max_voltage_v
                                                            ))
                                                            .monospace()
                                                            .size(11.0)
                                                            .color(text_muted),
                                                        );
                                                        ui.add_space(12.0);
                                                        ui.horizontal_wrapped(|ui| {
                                                            let select_label = if is_selected {
                                                                "Open Board & Flash"
                                                            } else {
                                                                "Load Board"
                                                            };
                                                            let open_btn = egui::Button::new(
                                                                RichText::new(select_label)
                                                                    .size(12.0)
                                                                    .strong()
                                                                    .color(if is_selected {
                                                                        theme.primary_content()
                                                                    } else {
                                                                        text_main
                                                                    }),
                                                            )
                                                            .fill(if is_selected {
                                                                theme.primary()
                                                            } else {
                                                                theme.base_100()
                                                            })
                                                            .stroke(Stroke::new(
                                                                1.0,
                                                                if is_selected {
                                                                    theme.primary()
                                                                } else {
                                                                    border_subtle
                                                                },
                                                            ))
                                                            .corner_radius(CornerRadius::same(6));
                                                            if ui.add_sized([132.0, 32.0], open_btn).clicked() {
                                                                close_modal = true;
                                                                if is_selected {
                                                                    action = Some(HomeAction::LaunchSetup {
                                                                        board_id: Some(cfg.board.name.clone()),
                                                                    });
                                                                } else {
                                                                    action = Some(HomeAction::SelectBoard {
                                                                        board_name: cfg.board.name.clone(),
                                                                    });
                                                                }
                                                            }

                                                            if entry.path.is_some() || entry.raw_cfg.is_some() {
                                                                let edit_btn = egui::Button::new(
                                                                    RichText::new("Edit .cfg")
                                                                        .size(12.0)
                                                                        .color(text_muted),
                                                                )
                                                                .fill(theme.base_100())
                                                                .stroke(Stroke::new(1.0, border_subtle))
                                                                .corner_radius(CornerRadius::same(6));
                                                                if ui.add_sized([76.0, 32.0], edit_btn).clicked() {
                                                                    close_modal = true;
                                                                    action = Some(HomeAction::OpenBoardCfg {
                                                                        cfg_path: if path_str.is_empty() {
                                                                            None
                                                                        } else {
                                                                            Some(path_str.clone())
                                                                        },
                                                                        raw_cfg: entry.raw_cfg.clone(),
                                                                        board_name: cfg.board.name.clone(),
                                                                    });
                                                                }
                                                            }
                                                        });
                                                    });
                                                });
                                        },
                                    );
                                }
                            });
                            ui.add_space(10.0);
                        }
                    });
            });

        if close_modal {
            self.board_library_modal_open = false;
        }

        action
    }

    fn render_import_cfg_modal(&mut self, ui: &mut Ui, theme: &ThemeMode) -> Option<HomeAction> {
        if !self.import_cfg_modal_open {
            return None;
        }
        let mut action = None;
        if Self::render_modal_backdrop(ui.ctx(), "import_cfg_backdrop") {
            self.import_cfg_modal_open = false;
            return None;
        }
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();
        let border = theme.base_300();
        let viewport = ui.ctx().content_rect();
        let modal_w = (viewport.width() * 0.78).clamp(320.0, 820.0);
        let modal_h = (viewport.height() * 0.74).clamp(360.0, 620.0);
        let editor_h = (modal_h - 170.0).max(180.0);

        egui::Window::new("Import / Paste Any barefoc.cfg")
            .order(Order::Foreground)
            .collapsible(false)
            .resizable(false)
            .fixed_size(Vec2::new(modal_w, modal_h))
            .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
            .show(ui.ctx(), |ui| {
                let inner_w = (modal_w - 24.0).max(280.0);
                ui.set_width(inner_w);
                ui.set_max_width(inner_w);

                ui.label(
                    RichText::new("Paste any board's `barefoc.cfg` below. The workbench will parse its motors, sensors, kinematics, and safety limits automatically.")
                        .size(12.5)
                        .color(text_muted),
                );
                ui.add_space(8.0);

                egui::ScrollArea::vertical()
                    .id_salt("import_cfg_scroll")
                    .max_height(editor_h)
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        ui.add(
                            egui::TextEdit::multiline(&mut self.import_cfg_text)
                                .code_editor()
                                .desired_width(f32::INFINITY)
                                .desired_rows(16)
                                .hint_text("[board]\nname: my_quad_driver\nmcu: stm32g431cb\n..."),
                        );
                    });

                ui.add_space(8.0);

                // Live validation preview
                let parsed = if self.import_cfg_text.trim().is_empty() {
                    None
                } else {
                    Some(parse_barefoc_cfg(&self.import_cfg_text))
                };

                match &parsed {
                    Some(Ok(cfg)) => {
                        let m_count: usize = cfg
                            .motor_driver_slots()
                            .iter()
                            .map(|(_, md)| md.channel_count().max(1))
                            .sum::<usize>()
                            .max(1);
                        let s_count = cfg.sensor.len();
                        let j_count = cfg.kinematics.len();
                        ui.label(
                            RichText::new(format!(
                                "Valid config: {} ({}) · {} motor(s) · {} sensor(s) · {} joint(s)",
                                cfg.board.name, cfg.board.mcu, m_count, s_count, j_count
                            ))
                            .monospace()
                            .size(12.0)
                            .color(theme.success()),
                        );
                    }
                    Some(Err(err)) => {
                        ui.label(
                            RichText::new(format!("Parse error: {err}"))
                                .size(11.5)
                                .color(theme.error()),
                        );
                    }
                    None => {
                        ui.label(
                            RichText::new("Waiting for barefoc.cfg content...")
                                .size(11.5)
                                .color(text_muted),
                        );
                    }
                }

                if !self.import_cfg_error.is_empty() {
                    ui.label(RichText::new(&self.import_cfg_error).size(11.5).color(theme.error()));
                }

                ui.add_space(12.0);
                ui.horizontal(|ui| {
                    if ui.add_sized([84.0, 34.0], egui::Button::new("Cancel")).clicked() {
                        self.import_cfg_modal_open = false;
                    }

                    let sample_btn = egui::Button::new(RichText::new("Load 2-Motor Sample").size(12.0).color(text_main))
                        .fill(theme.base_100())
                        .stroke(Stroke::new(1.0, border))
                        .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([152.0, 34.0], sample_btn).clicked() {
                        let mut tmp = Self::default();
                        tmp.new_project_name = "dual_wrist_g4".to_string();
                        tmp.new_project_chip = "stm32g431cb".to_string();
                        tmp.new_project_motor_count = 2;
                        self.import_cfg_text = tmp.generate_starter_cfg();
                    }

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let can_load = matches!(&parsed, Some(Ok(_)));
                        let load_btn = egui::Button::new(
                            RichText::new("Load Board into Workbench")
                                .strong()
                                .color(theme.primary_content()),
                        )
                        .fill(theme.primary())
                        .stroke(Stroke::new(1.0, theme.primary()))
                        .corner_radius(CornerRadius::same(6));
                        if ui
                            .add_enabled_ui(can_load, |ui| ui.add_sized([196.0, 34.0], load_btn))
                            .inner
                            .clicked()
                        {
                            if let Some(Ok(cfg)) = parsed {
                                self.import_cfg_modal_open = false;
                                action = Some(HomeAction::ImportCfg {
                                    name: cfg.board.name,
                                    raw_cfg: self.import_cfg_text.clone(),
                                });
                            }
                        }
                    });
                });
            });

        action
    }

    fn render_new_project_modal(&mut self, ui: &mut Ui, theme: &ThemeMode) -> Option<HomeAction> {
        if !self.new_project_modal_open {
            return None;
        }
        let mut action = None;
        if Self::render_modal_backdrop(ui.ctx(), "new_project_backdrop") {
            self.new_project_modal_open = false;
            return None;
        }
        let text_muted = theme.text_muted();
        let border_subtle = theme.base_300();
        let viewport = ui.ctx().content_rect();
        let modal_w = (viewport.width() * 0.62).clamp(340.0, 560.0);

        egui::Window::new("Create Custom Board Config")
            .order(Order::Foreground)
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
            .show(ui.ctx(), |ui| {
                let inner_w = (modal_w - 24.0).max(300.0);
                ui.set_width(inner_w);
                ui.set_max_width(inner_w);

                ui.horizontal(|ui| {
                    ui.label(RichText::new("Project Type:").color(text_muted));
                    ui.radio_value(&mut self.new_project_is_bareboot, false, "BareFOC (Motor)");
                    ui.radio_value(&mut self.new_project_is_bareboot, true, "BareBOOT (Bootloader)");
                });
                ui.add_space(10.0);
                egui::Grid::new("new_project_modal_grid")
                    .num_columns(2)
                    .spacing(Vec2::new(16.0, 10.0))
                    .show(ui, |ui| {
                        ui.label(RichText::new("Board Name:").color(text_muted));
                        ui.add(
                            egui::TextEdit::singleline(&mut self.new_project_name)
                                .desired_width((inner_w - 150.0).clamp(150.0, 320.0)),
                        );
                        ui.end_row();

                        ui.label(RichText::new("Target MCU:").color(text_muted));
                        egui::ComboBox::from_id_salt("modal_mcu_select")
                            .selected_text(&self.new_project_chip)
                            .width((inner_w - 150.0).clamp(150.0, 260.0))
                            .show_ui(ui, |ui| {
                                for chip in ["stm32h503kbu6", "stm32f405rg", "stm32g431cb", "ch32v203c8t6", "ch32l103k8u6", "rp2350"] {
                                    ui.selectable_value(&mut self.new_project_chip, chip.to_string(), chip);
                                }
                            });
                        ui.end_row();

                        if self.new_project_is_bareboot {
                            ui.label(RichText::new("Boot Transport:").color(text_muted));
                            egui::ComboBox::from_id_salt("modal_boot_bus_select")
                                .selected_text(&self.new_project_bus)
                                .width(180.0)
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
                                    if ui
                                        .add(
                                            egui::DragValue::new(&mut addr)
                                                .range(0x08..=0x77)
                                                .hexadecimal(2, false, true),
                                        )
                                        .changed()
                                    {
                                        self.new_project_static_addr = addr as u8;
                                    }
                                    ui.label(RichText::new("7-bit I2C address").size(11.0).color(text_muted));
                                });
                                ui.end_row();
                            }
                        } else {
                            ui.label(RichText::new("Motor Channels:").color(text_muted));
                            ui.horizontal(|ui| {
                                for n in 1..=4usize {
                                    ui.selectable_value(&mut self.new_project_motor_count, n, format!("{n}"));
                                }
                            });
                            ui.end_row();

                            ui.label(RichText::new("Gate Driver:").color(text_muted));
                            egui::ComboBox::from_id_salt("modal_gate_drv_select")
                                .selected_text(&self.new_project_driver)
                                .width(180.0)
                                .show_ui(ui, |ui| {
                                    for drv in ["drv8311", "drv8301", "3pwm", "6pwm"] {
                                        ui.selectable_value(&mut self.new_project_driver, drv.to_string(), drv);
                                    }
                                });
                            ui.end_row();

                            ui.label(RichText::new("Rotor Sensor:").color(text_muted));
                            egui::ComboBox::from_id_salt("modal_rotor_sensor_select")
                                .selected_text(&self.new_project_sensor)
                                .width(200.0)
                                .show_ui(ui, |ui| {
                                    for sens in [
                                        "mt6701_ssi",
                                        "as5600_i2c",
                                        "as5048a_spi",
                                        "hall",
                                        "sensorless_bemf",
                                        "sensorless_ortega",
                                        "sensorless_hfi",
                                    ] {
                                        ui.selectable_value(&mut self.new_project_sensor, sens.to_string(), sens);
                                    }
                                });
                            ui.end_row();
                        }
                    });

                ui.add_space(16.0);
                ui.horizontal(|ui| {
                    if ui.add_sized([84.0, 34.0], egui::Button::new("Cancel")).clicked() {
                        self.new_project_modal_open = false;
                    }

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let create_btn = egui::Button::new(
                            RichText::new("Create Config").strong().color(theme.primary_content()),
                        )
                        .fill(theme.primary())
                        .stroke(Stroke::new(1.0, border_subtle))
                        .corner_radius(CornerRadius::same(6));

                        if ui.add_sized([132.0, 34.0], create_btn).clicked() {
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
        assert_eq!(state.new_project_motor_count, 1);
        assert!(!state.board_library_modal_open);
        assert!(!state.new_project_modal_open);
        assert!(!state.import_cfg_modal_open);
        assert!(!state.new_project_is_bareboot);
        assert!(state.expanded_transports[0]);
    }

    #[test]
    fn test_new_project_starter_cfg_generation_multi_motor() {
        let mut state = HomeState::default();
        for n in [1usize, 2, 4] {
            state.new_project_motor_count = n;
            let foc_cfg = state.generate_starter_cfg();
            let parsed = bareconfig_core::bsp::schema::parse_barefoc_cfg(&foc_cfg)
                .expect("generated BareFOC cfg must parse");
            assert_eq!(parsed.motor_driver_slots().len(), n);
            assert_eq!(parsed.sensor.len(), n);
        }

        state.new_project_is_bareboot = true;
        let boot_cfg = state.generate_starter_cfg();
        assert!(bareconfig_core::bsp::schema::parse_bareboot_cfg(&boot_cfg).is_ok());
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
        assert!(bareconfig_core::bsp::schema::parse_bareboot_cfg(&cfg).is_ok());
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
        assert!(cfg.contains("address: 0x40"));
        assert!(bareconfig_core::bsp::schema::parse_bareboot_cfg(&cfg).is_ok());
    }
}
