//! Stage 1: Full-Width Home Dashboard for bareConfig Workbench.
//!
//! Provides an approachable, board-agnostic home hub (no sidebar):
//! - Live Workbench Readiness & Quick-Jump Strip (Board & Flash, Board Setup, Joints & Drive)
//! - Side-by-side Offline Simulation vs. Physical Hardware connection cards
//! - Dynamic Any-Board Library with `Import / Paste .cfg`, `+ Custom Board` (1–4 motors), and GitHub Sync

use egui::{Align, CornerRadius, Frame, Layout, Margin, RichText, Stroke, Ui, Vec2};
use crate::bsp::discovery::DiscoveredBoard;
use crate::bsp::schema::parse_barefoc_cfg;
use crate::engine::transports::{AdapterKind, DetectedAdapter};
use crate::icons;
use crate::theme::ThemeMode;

/// Dynamic hardware & workflow readiness summary rendered on the Home Dashboard.
pub struct HomeDashboardSummary<'a> {
    pub board_name: &'a str,
    pub mcu: &'a str,
    pub motor_count: usize,
    pub enabled_motor_count: usize,
    pub aligned_motor_count: usize,
    pub sensor_count: usize,
    pub joint_count: usize,
}

pub enum HomeAction {
    None,
    RefreshAdapters,
    SyncFromGithub,
    StartSimulation,
    Connect { transport: usize, port: String, baud: u32 },
    SelectBoard { board_name: String },
    ImportCfg { name: String, raw_cfg: String },
    OpenBarefocProject { cfg_path: String },
    OpenBarebootTarget { cfg_path: String },
    OpenBoardCfg {
        cfg_path: Option<String>,
        raw_cfg: Option<String>,
        board_name: String,
    },
    LaunchSetup { board_id: Option<String> },
    LaunchCalibrate,
    LaunchJoints,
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
    pub show_manual_bus: bool,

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
}

impl Default for HomeState {
    fn default() -> Self {
        Self {
            selected_port: "/dev/ttyACM0".to_string(),
            selected_baud: 250000,
            selected_transport: 1,
            show_manual_bus: false,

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
        }
    }
}

impl HomeState {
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
        detected_adapters: &[DetectedAdapter],
        summary: &HomeDashboardSummary<'_>,
        is_connected: bool,
        node_verified: bool,
        connection_info: &str,
        github_syncing: bool,
    ) -> HomeAction {
        let mut action = HomeAction::None;
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();

        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, |ui| {
                // Reserve slight breathing room so vertical scrollbar never causes right-edge clip
                let content_w = (ui.available_width() - 4.0).max(260.0);
                ui.set_max_width(content_w);
                ui.vertical(|ui| {
                    // Header
                    ui.horizontal_wrapped(|ui| {
                        icons::render_icon(ui, "cpu", 22.0, theme.primary());
                        ui.add_space(4.0);
                        ui.label(
                            RichText::new("bareConfig Workbench")
                                .size(20.0)
                                .strong()
                                .color(text_main),
                        );
                        ui.add_space(8.0);
                        let status_text = if is_connected && node_verified {
                            format!("Online · {connection_info}")
                        } else if is_connected {
                            format!("Connecting · {connection_info}")
                        } else {
                            "Offline".to_string()
                        };
                        let status_col = if is_connected && node_verified {
                            theme.success()
                        } else if is_connected {
                            theme.warning()
                        } else {
                            text_muted
                        };
                        ui.label(
                            RichText::new(status_text)
                                .monospace()
                                .size(12.0)
                                .strong()
                                .color(status_col),
                        );
                    });
                    ui.add_space(2.0);
                    ui.label(
                        RichText::new("Connect any BareFOC board or start Offline Simulation, load any `.cfg`, configure drivers & sensors, then build and drive joints.")
                            .size(13.0)
                            .color(text_muted),
                    );
                    ui.add_space(14.0);

                    // Section 1: Workbench Readiness & Quick-Jump Strip
                    if let Some(a) = self.render_readiness_strip(ui, theme, summary, is_connected && node_verified, content_w) {
                        action = a;
                    }

                    ui.add_space(14.0);

                    // Section 2: Connection Cards (Simulation vs Physical Hardware)
                    let two_col = content_w >= 760.0;
                    let sim_active = is_connected && connection_info.to_ascii_lowercase().contains("sim");
                    if two_col {
                        let gap = 12.0;
                        let col_w = ((content_w - gap - 2.0) / 2.0).floor().max(260.0);
                        ui.horizontal_top(|ui| {
                            ui.spacing_mut().item_spacing.x = gap;
                            ui.allocate_ui_with_layout(
                                Vec2::new(col_w, 0.0),
                                Layout::top_down(Align::LEFT),
                                |ui| {
                                    ui.set_max_width(col_w);
                                    if let Some(a) = self.render_simulation_card(ui, theme, sim_active, summary, col_w) {
                                        action = a;
                                    }
                                },
                            );
                            ui.allocate_ui_with_layout(
                                Vec2::new(col_w, 0.0),
                                Layout::top_down(Align::LEFT),
                                |ui| {
                                    ui.set_max_width(col_w);
                                    if let Some(a) = self.render_hardware_card(ui, theme, detected_adapters, col_w) {
                                        action = a;
                                    }
                                },
                            );
                        });
                    } else {
                        if let Some(a) = self.render_simulation_card(ui, theme, sim_active, summary, content_w) {
                            action = a;
                        }
                        ui.add_space(10.0);
                        if let Some(a) = self.render_hardware_card(ui, theme, detected_adapters, content_w) {
                            action = a;
                        }
                    }

                    ui.add_space(18.0);

                    // Section 3: Any-Board Library
                    if let Some(a) = self.render_boards_grid(
                        ui,
                        theme,
                        discovered_boards,
                        summary.board_name,
                        github_syncing,
                        content_w,
                    ) {
                        action = a;
                    }
                });
            });

        if let Some(a) = self.render_new_project_modal(ui, theme) {
            action = a;
        }
        if let Some(a) = self.render_import_cfg_modal(ui, theme) {
            action = a;
        }

        action
    }

    fn render_readiness_strip(
        &self,
        ui: &mut Ui,
        theme: &ThemeMode,
        summary: &HomeDashboardSummary<'_>,
        node_ready: bool,
        avail_w: f32,
    ) -> Option<HomeAction> {
        let mut action = None;
        let bg_card = theme.base_200();
        let border = theme.base_300();
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();
        let accent = theme.accent_barefoc();

        let gap = 12.0;
        let three_col = avail_w >= 860.0;
        let col_w = if three_col {
            ((avail_w - gap * 2.0 - 2.0) / 3.0).floor().max(220.0)
        } else {
            avail_w
        };
        let inner_w = (col_w - 30.0).max(160.0);

        let render_card_1 = |ui: &mut Ui, action: &mut Option<HomeAction>| {
            Frame::new()
                .fill(bg_card)
                .stroke(Stroke::new(1.0, border))
                .corner_radius(CornerRadius::same(8))
                .inner_margin(Margin::same(14))
                .show(ui, |ui| {
                    ui.set_width(inner_w);
                    ui.set_max_width(inner_w);
                    ui.horizontal(|ui| {
                        icons::render_icon(ui, "bolt", 16.0, accent);
                        ui.label(RichText::new("Board & Flash").size(14.0).strong().color(text_main));
                    });
                    ui.add_space(4.0);
                    let b_name = if summary.board_name.is_empty() {
                        "No board loaded"
                    } else {
                        summary.board_name
                    };
                    ui.label(
                        RichText::new(format!("{b_name} · {}", summary.mcu))
                            .monospace()
                            .size(12.0)
                            .color(accent),
                    );
                    ui.label(
                        RichText::new("Inspect pins, host bus, `.cfg`, and flash firmware.")
                            .size(11.5)
                            .color(text_muted),
                    );
                    ui.add_space(10.0);
                    let btn = egui::Button::new(RichText::new("Open Board & Flash").size(12.0).strong().color(text_main))
                        .fill(theme.base_100())
                        .stroke(Stroke::new(1.0, border))
                        .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([156.0, 32.0], btn).clicked() {
                        *action = Some(HomeAction::LaunchSetup { board_id: None });
                    }
                });
        };

        let render_card_2 = |ui: &mut Ui, action: &mut Option<HomeAction>| {
            let all_aligned = summary.enabled_motor_count > 0
                && summary.aligned_motor_count >= summary.enabled_motor_count;
            let stroke_col = if node_ready && all_aligned {
                theme.success()
            } else if node_ready {
                theme.primary()
            } else {
                border
            };
            Frame::new()
                .fill(bg_card)
                .stroke(Stroke::new(1.0, stroke_col))
                .corner_radius(CornerRadius::same(8))
                .inner_margin(Margin::same(14))
                .show(ui, |ui| {
                    ui.set_width(inner_w);
                    ui.set_max_width(inner_w);
                    ui.horizontal(|ui| {
                        icons::render_icon(ui, "settings", 16.0, if all_aligned { theme.success() } else { theme.primary() });
                        ui.label(RichText::new("Board Setup").size(14.0).strong().color(text_main));
                    });
                    ui.add_space(4.0);
                    ui.label(
                        RichText::new(format!(
                            "{} Motor{} · {} Sensor{} · {}/{} Aligned",
                            summary.motor_count,
                            if summary.motor_count == 1 { "" } else { "s" },
                            summary.sensor_count,
                            if summary.sensor_count == 1 { "" } else { "s" },
                            summary.aligned_motor_count,
                            summary.enabled_motor_count
                        ))
                        .monospace()
                        .size(12.0)
                        .color(if all_aligned { theme.success() } else { text_main }),
                    );
                    ui.label(
                        RichText::new("Enable drivers, configure sensors, open-loop test & diagnostics.")
                            .size(11.5)
                            .color(text_muted),
                    );
                    ui.add_space(10.0);
                    let btn = egui::Button::new(
                        RichText::new("Open Board Setup")
                            .size(12.0)
                            .strong()
                            .color(if node_ready { theme.primary_content() } else { text_main }),
                    )
                    .fill(if node_ready { theme.primary() } else { theme.base_100() })
                    .stroke(Stroke::new(1.0, if node_ready { theme.primary() } else { border }))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([156.0, 32.0], btn).clicked() {
                        *action = Some(HomeAction::LaunchCalibrate);
                    }
                });
        };

        let render_card_3 = |ui: &mut Ui, action: &mut Option<HomeAction>| {
            Frame::new()
                .fill(bg_card)
                .stroke(Stroke::new(1.0, border))
                .corner_radius(CornerRadius::same(8))
                .inner_margin(Margin::same(14))
                .show(ui, |ui| {
                    ui.set_width(inner_w);
                    ui.set_max_width(inner_w);
                    ui.horizontal(|ui| {
                        icons::render_icon(ui, "compass", 16.0, accent);
                        ui.label(RichText::new("Joints & Drive").size(14.0).strong().color(text_main));
                    });
                    ui.add_space(4.0);
                    ui.label(
                        RichText::new(format!(
                            "{} Actuator Joint{} · PID & Live Scope",
                            summary.joint_count,
                            if summary.joint_count == 1 { "" } else { "s" }
                        ))
                        .monospace()
                        .size(12.0)
                        .color(text_main),
                    );
                    ui.label(
                        RichText::new("Build 1/2-DOF kinematics, dual-encoders, tune PID & drive.")
                            .size(11.5)
                            .color(text_muted),
                    );
                    ui.add_space(10.0);
                    ui.horizontal_wrapped(|ui| {
                        let joints_btn = egui::Button::new(RichText::new("Joints").size(12.0).strong().color(text_main))
                            .fill(theme.base_100())
                            .stroke(Stroke::new(1.0, border))
                            .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([78.0, 32.0], joints_btn).clicked() {
                            *action = Some(HomeAction::LaunchJoints);
                        }
                        let drive_btn = egui::Button::new(RichText::new("Drive & Scope").size(12.0).strong().color(accent))
                            .fill(theme.base_100())
                            .stroke(Stroke::new(1.0, border))
                            .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([108.0, 32.0], drive_btn).clicked() {
                            *action = Some(HomeAction::LaunchStudio);
                        }
                    });
                });
        };

        if three_col {
            ui.horizontal_top(|ui| {
                ui.spacing_mut().item_spacing.x = gap;
                ui.allocate_ui_with_layout(Vec2::new(col_w, 0.0), Layout::top_down(Align::LEFT), |ui| {
                    ui.set_max_width(col_w);
                    render_card_1(ui, &mut action);
                });
                ui.allocate_ui_with_layout(Vec2::new(col_w, 0.0), Layout::top_down(Align::LEFT), |ui| {
                    ui.set_max_width(col_w);
                    render_card_2(ui, &mut action);
                });
                ui.allocate_ui_with_layout(Vec2::new(col_w, 0.0), Layout::top_down(Align::LEFT), |ui| {
                    ui.set_max_width(col_w);
                    render_card_3(ui, &mut action);
                });
            });
        } else {
            render_card_1(ui, &mut action);
            ui.add_space(8.0);
            render_card_2(ui, &mut action);
            ui.add_space(8.0);
            render_card_3(ui, &mut action);
        }

        action
    }

    fn render_simulation_card(
        &mut self,
        ui: &mut Ui,
        theme: &ThemeMode,
        sim_active: bool,
        summary: &HomeDashboardSummary<'_>,
        outer_w: f32,
    ) -> Option<HomeAction> {
        let mut action = None;
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();
        let inner_w = (outer_w - 34.0).max(180.0);

        Frame::new()
            .fill(theme.base_200())
            .stroke(Stroke::new(
                if sim_active { 1.5 } else { 1.0 },
                if sim_active { theme.primary() } else { theme.base_300() },
            ))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(16))
            .show(ui, |ui| {
                ui.set_width(inner_w);
                ui.set_max_width(inner_w);
                ui.horizontal(|ui| {
                    icons::render_icon(ui, "play", 18.0, theme.primary());
                    ui.add_space(4.0);
                    ui.label(RichText::new("Offline Simulation").size(15.0).strong().color(text_main));
                    if sim_active {
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            ui.label(RichText::new("Active").size(12.0).strong().color(theme.success()));
                        });
                    }
                });
                ui.add_space(6.0);
                ui.label(
                    RichText::new(format!(
                        "Dynamically simulates {} ({} motor{} & {} sensor{}), open-loop nudge, dual-encoder deflection, FOC vectors, and live scope.",
                        if summary.board_name.is_empty() { "your active board" } else { summary.board_name },
                        summary.motor_count,
                        if summary.motor_count == 1 { "" } else { "s" },
                        summary.sensor_count,
                        if summary.sensor_count == 1 { "" } else { "s" },
                    ))
                    .size(12.5)
                    .color(text_muted),
                );
                ui.add_space(12.0);

                ui.horizontal_wrapped(|ui| {
                    let label = if sim_active {
                        "Restart Simulation"
                    } else {
                        "Start Offline Simulation"
                    };
                    let btn = egui::Button::new(
                        RichText::new(label)
                            .size(13.0)
                            .strong()
                            .color(if sim_active { text_main } else { theme.primary_content() }),
                    )
                    .fill(if sim_active { theme.base_100() } else { theme.primary() })
                    .stroke(Stroke::new(1.0, if sim_active { theme.base_300() } else { theme.primary() }))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([176.0, 34.0], btn).clicked() {
                        action = Some(HomeAction::StartSimulation);
                    }

                    if sim_active {
                        let setup_btn = egui::Button::new(
                            RichText::new("Go to Board Setup").size(12.5).color(text_main),
                        )
                        .fill(theme.base_100())
                        .stroke(Stroke::new(1.0, theme.base_300()))
                        .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([148.0, 34.0], setup_btn).clicked() {
                            action = Some(HomeAction::LaunchCalibrate);
                        }
                    }
                });
            });

        action
    }

    fn render_hardware_card(
        &mut self,
        ui: &mut Ui,
        theme: &ThemeMode,
        detected_adapters: &[DetectedAdapter],
        outer_w: f32,
    ) -> Option<HomeAction> {
        let mut action = None;
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();
        let border_subtle = theme.base_300();
        let inner_w = (outer_w - 34.0).max(180.0);

        Frame::new()
            .fill(theme.base_200())
            .stroke(Stroke::new(1.0, border_subtle))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(16))
            .show(ui, |ui| {
                ui.set_width(inner_w);
                ui.set_max_width(inner_w);
                ui.horizontal(|ui| {
                    icons::render_icon(ui, "link", 18.0, theme.accent_barefoc());
                    ui.add_space(4.0);
                    ui.label(RichText::new("Connect Physical Hardware").size(15.0).strong().color(text_main));
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let refresh_btn = egui::Button::new(RichText::new("Refresh").size(12.0).color(text_main))
                            .fill(theme.base_100())
                            .stroke(Stroke::new(1.0, border_subtle))
                            .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([72.0, 28.0], refresh_btn).clicked() {
                            action = Some(HomeAction::RefreshAdapters);
                        }
                    });
                });

                ui.add_space(6.0);
                if detected_adapters.is_empty() {
                    #[cfg(target_arch = "wasm32")]
                    let empty_hint = "Browser mode runs Offline Simulation out of the box. For native USB Serial, I2C/I3C, SocketCAN, or SWD probes, run the desktop binary or open Manual Bus Settings.";
                    #[cfg(not(target_arch = "wasm32"))]
                    let empty_hint = "No USB Serial, CAN, I2C, or SWD probes detected yet. Plug in your adapter and click Refresh, or expand Manual Bus Settings.";

                    ui.label(RichText::new(empty_hint).size(12.5).color(text_muted));
                } else {
                    ui.label(
                        RichText::new("Detected adapters (click to connect):")
                            .size(12.0)
                            .color(text_muted),
                    );
                    ui.add_space(4.0);
                    ui.horizontal_wrapped(|ui| {
                        for adapter in detected_adapters.iter().take(6) {
                            let btn = egui::Button::new(
                                RichText::new(&adapter.label).size(12.5).strong().color(text_main),
                            )
                            .fill(theme.base_100())
                            .stroke(Stroke::new(1.0, border_subtle))
                            .corner_radius(CornerRadius::same(6));
                            if ui.add_sized([0.0, 32.0], btn).clicked() {
                                self.selected_port = adapter.path_or_id.clone();
                                self.selected_transport = match adapter.kind {
                                    AdapterKind::Serial => 1,
                                    AdapterKind::I2c => 2,
                                    AdapterKind::I3c => 3,
                                    AdapterKind::Can => 4,
                                    AdapterKind::ProbeRs => 5,
                                };
                                action = Some(HomeAction::Connect {
                                    transport: self.selected_transport,
                                    port: self.selected_port.clone(),
                                    baud: self.selected_baud,
                                });
                            }
                        }
                    });
                }

                ui.add_space(10.0);
                let toggle_label = if self.show_manual_bus {
                    "Hide Manual Bus Settings"
                } else {
                    "Manual Bus Settings (UART / I2C / CAN / SWD)"
                };
                if ui
                    .add(
                        egui::Button::new(RichText::new(toggle_label).size(12.0).color(theme.info()))
                            .fill(theme.base_100())
                            .stroke(Stroke::new(1.0, border_subtle))
                            .corner_radius(CornerRadius::same(6)),
                    )
                    .clicked()
                {
                    self.show_manual_bus = !self.show_manual_bus;
                }

                if self.show_manual_bus {
                    ui.add_space(8.0);
                    ui.separator();
                    ui.add_space(8.0);
                    ui.horizontal_wrapped(|ui| {
                        egui::ComboBox::from_id_salt("home_quick_transport_cb")
                            .selected_text(match self.selected_transport {
                                0 => "Simulation (Offline)",
                                1 => "USB Serial (UART)",
                                2 => "I2C Bus",
                                3 => "I3C Bus",
                                4 => "CAN Bus",
                                5 => "SWD Probe (probe-rs)",
                                _ => "Unknown",
                            })
                            .width(180.0)
                            .show_ui(ui, |ui| {
                                ui.selectable_value(&mut self.selected_transport, 0, "Simulation (Offline)");
                                ui.selectable_value(&mut self.selected_transport, 1, "USB Serial (UART)");
                                ui.selectable_value(&mut self.selected_transport, 2, "I2C Bus");
                                ui.selectable_value(&mut self.selected_transport, 3, "I3C Bus");
                                ui.selectable_value(&mut self.selected_transport, 4, "CAN Bus");
                                ui.selectable_value(&mut self.selected_transport, 5, "SWD Probe (probe-rs)");
                            });

                        if self.selected_transport != 0 {
                            ui.add(egui::TextEdit::singleline(&mut self.selected_port).desired_width(150.0));
                        }

                        if self.selected_transport == 1 {
                            egui::ComboBox::from_id_salt("home_quick_baud_cb")
                                .selected_text(format!("{} baud", self.selected_baud))
                                .width(120.0)
                                .show_ui(ui, |ui| {
                                    for b in [115200, 250000, 500000, 921600, 1000000, 2000000] {
                                        ui.selectable_value(&mut self.selected_baud, b, format!("{b} baud"));
                                    }
                                });
                        }

                        let connect_btn = egui::Button::new(
                            RichText::new("Connect").size(12.5).strong().color(theme.primary_content()),
                        )
                        .fill(theme.primary())
                        .stroke(Stroke::new(1.0, theme.primary()))
                        .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([92.0, 30.0], connect_btn).clicked() {
                            action = Some(HomeAction::Connect {
                                transport: self.selected_transport,
                                port: self.selected_port.clone(),
                                baud: self.selected_baud,
                            });
                        }
                    });
                }
            });

        action
    }

    fn render_boards_grid(
        &mut self,
        ui: &mut Ui,
        theme: &ThemeMode,
        discovered_boards: &[DiscoveredBoard],
        selected_board_name: &str,
        github_syncing: bool,
        avail_w: f32,
    ) -> Option<HomeAction> {
        let mut action = None;
        let bg_card = theme.base_200();
        let border_subtle = theme.base_300();
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();
        let accent_cyan = theme.accent_barefoc();

        ui.vertical(|ui| {
            // Responsive header: inline on wide viewports, wrapped 2-row on narrow/medium viewports
            let render_header_actions = |ui: &mut Ui,
                                         state_new: &mut bool,
                                         state_import: &mut bool,
                                         state_import_err: &mut String,
                                         action: &mut Option<HomeAction>| {
                let import_btn = egui::Button::new(
                    RichText::new("Import / Paste .cfg").size(12.0).strong().color(accent_cyan),
                )
                .fill(theme.base_100())
                .stroke(Stroke::new(1.0, accent_cyan))
                .corner_radius(CornerRadius::same(6))
                .min_size(Vec2::new(130.0, 30.0));
                if ui.add(import_btn).clicked() {
                    state_import_err.clear();
                    *state_import = true;
                }

                let new_btn = egui::Button::new(
                    RichText::new("+ Custom Board").size(12.0).strong().color(text_main),
                )
                .fill(theme.base_100())
                .stroke(Stroke::new(1.0, border_subtle))
                .corner_radius(CornerRadius::same(6))
                .min_size(Vec2::new(116.0, 30.0));
                if ui.add(new_btn).clicked() {
                    *state_new = true;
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
                .corner_radius(CornerRadius::same(6))
                .min_size(Vec2::new(132.0, 30.0));
                if ui.add_enabled(!github_syncing, sync_btn).clicked() {
                    *action = Some(HomeAction::SyncFromGithub);
                }
            };

            if avail_w >= 820.0 {
                ui.horizontal(|ui| {
                    icons::render_icon(ui, "cpu", 18.0, accent_cyan);
                    ui.add_space(4.0);
                    ui.label(
                        RichText::new("Board Library (Any `.cfg` Supported)")
                            .size(16.0)
                            .strong()
                            .color(text_main),
                    );
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        render_header_actions(
                            ui,
                            &mut self.new_project_modal_open,
                            &mut self.import_cfg_modal_open,
                            &mut self.import_cfg_error,
                            &mut action,
                        );
                    });
                });
            } else {
                ui.horizontal(|ui| {
                    icons::render_icon(ui, "cpu", 18.0, accent_cyan);
                    ui.add_space(4.0);
                    ui.label(
                        RichText::new("Board Library (Any `.cfg` Supported)")
                            .size(16.0)
                            .strong()
                            .color(text_main),
                    );
                });
                ui.add_space(6.0);
                ui.horizontal_wrapped(|ui| {
                    render_header_actions(
                        ui,
                        &mut self.new_project_modal_open,
                        &mut self.import_cfg_modal_open,
                        &mut self.import_cfg_error,
                        &mut action,
                    );
                });
            }

            ui.add_space(4.0);
            ui.label(
                RichText::new("Select a discovered board, import any custom `barefoc.cfg`, or generate a 1–4 motor board. The entire workbench adapts dynamically to its motor channels, sensors, and joints.")
                    .size(12.5)
                    .color(text_muted),
            );
            ui.add_space(10.0);

            if discovered_boards.is_empty() {
                ui.label(RichText::new("Loading board library...").size(13.0).color(text_muted));
                return;
            }

            let spacing = 10.0;
            let cols: usize = if avail_w >= 960.0 {
                3
            } else if avail_w >= 620.0 {
                2
            } else {
                1
            };
            let card_w = ((avail_w - spacing * (cols.saturating_sub(1) as f32) - 2.0) / cols as f32)
                .floor()
                .max(220.0);
            let inner_w = (card_w - 30.0).max(160.0);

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
                                        ui.set_width(inner_w);
                                        ui.set_max_width(inner_w);
                                        ui.vertical(|ui| {
                                            ui.horizontal(|ui| {
                                                ui.label(RichText::new(&cfg.board.name).size(14.0).strong().color(text_main));
                                                if is_selected {
                                                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                                        ui.label(RichText::new("Active").size(11.5).strong().color(theme.success()));
                                                    });
                                                }
                                            });
                                            ui.label(
                                                RichText::new(&cfg.board.mcu)
                                                    .monospace()
                                                    .size(11.0)
                                                    .color(accent_cyan),
                                            );
                                            ui.add_space(4.0);
                                            ui.label(RichText::new(&cfg.board.description).size(12.0).color(text_muted));
                                            ui.add_space(6.0);
                                            ui.label(
                                                RichText::new(format!(
                                                    "{motor_count}M / {sensor_count}S  ·  {driver_str}  ·  {sensor_str}  ·  Max {:.0}V",
                                                    cfg.safety.max_voltage_v
                                                ))
                                                .monospace()
                                                .size(11.0)
                                                .color(text_muted),
                                            );
                                            ui.add_space(10.0);
                                            ui.horizontal_wrapped(|ui| {
                                                let select_label = if is_selected {
                                                    "Open Board & Flash"
                                                } else {
                                                    "Load This Board"
                                                };
                                                let open_btn = egui::Button::new(
                                                    RichText::new(select_label)
                                                        .size(12.0)
                                                        .strong()
                                                        .color(if is_selected { theme.primary_content() } else { text_main }),
                                                )
                                                .fill(if is_selected { theme.primary() } else { theme.base_100() })
                                                .stroke(Stroke::new(1.0, if is_selected { theme.primary() } else { border_subtle }))
                                                .corner_radius(CornerRadius::same(6));
                                                if ui.add_sized([132.0, 32.0], open_btn).clicked() {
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
                                                        RichText::new("Edit .cfg").size(12.0).color(text_muted),
                                                    )
                                                    .fill(theme.base_100())
                                                    .stroke(Stroke::new(1.0, border_subtle))
                                                    .corner_radius(CornerRadius::same(6));
                                                    if ui.add_sized([76.0, 32.0], edit_btn).clicked() {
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
                            },
                        );
                    }
                });
                ui.add_space(8.0);
            }
        });

        action
    }

    fn render_import_cfg_modal(&mut self, ui: &mut Ui, theme: &ThemeMode) -> Option<HomeAction> {
        if !self.import_cfg_modal_open {
            return None;
        }
        let mut action = None;
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();
        let border = theme.base_300();

        egui::Window::new("Import / Paste Any barefoc.cfg")
            .collapsible(false)
            .resizable(true)
            .default_width(540.0)
            .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
            .show(ui.ctx(), |ui| {
                ui.label(
                    RichText::new("Paste any board's `barefoc.cfg` below. The workbench will parse its motors, sensors, kinematics, and safety limits automatically.")
                        .size(12.5)
                        .color(text_muted),
                );
                ui.add_space(8.0);

                egui::ScrollArea::vertical()
                    .id_salt("import_cfg_scroll")
                    .max_height(260.0)
                    .show(ui, |ui| {
                        ui.add(
                            egui::TextEdit::multiline(&mut self.import_cfg_text)
                                .code_editor()
                                .desired_width(f32::INFINITY)
                                .desired_rows(14)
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
                    if ui.add_sized([148.0, 34.0], sample_btn).clicked() {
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
                        if ui.add_enabled(can_load, load_btn).clicked() {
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
        let text_muted = theme.text_muted();
        let border_subtle = theme.base_300();

        egui::Window::new("Create Custom Board Config")
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
            .show(ui.ctx(), |ui| {
                ui.set_width(380.0);
                ui.horizontal(|ui| {
                    ui.label(RichText::new("Project Type:").color(text_muted));
                    ui.radio_value(&mut self.new_project_is_bareboot, false, "BareFOC (Motor)");
                    ui.radio_value(&mut self.new_project_is_bareboot, true, "BareBOOT (Bootloader)");
                });
                ui.add_space(8.0);
                egui::Grid::new("new_project_modal_grid")
                    .num_columns(2)
                    .spacing(Vec2::new(14.0, 8.0))
                    .show(ui, |ui| {
                        ui.label(RichText::new("Board Name:").color(text_muted));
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

                ui.add_space(14.0);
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
        assert_eq!(state.new_project_motor_count, 1);
        assert!(!state.new_project_modal_open);
        assert!(!state.import_cfg_modal_open);
        assert!(!state.new_project_is_bareboot);
        assert!(!state.show_manual_bus);
    }

    #[test]
    fn test_new_project_starter_cfg_generation_multi_motor() {
        let mut state = HomeState::default();
        for n in [1usize, 2, 4] {
            state.new_project_motor_count = n;
            let foc_cfg = state.generate_starter_cfg();
            let parsed = crate::bsp::schema::parse_barefoc_cfg(&foc_cfg)
                .expect("generated BareFOC cfg must parse");
            assert_eq!(parsed.motor_driver_slots().len(), n);
            assert_eq!(parsed.sensor.len(), n);
        }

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
