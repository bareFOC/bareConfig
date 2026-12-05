//! Stage 1: Unified Connect & Board Selection View for bareConfig.
//!
//! Provides a calm, opinionated entry point with two unmistakable starting paths
//! (Offline Simulation vs. Physical Hardware), clean board preset cards, and
//! progressive disclosure for manual bus parameters and custom board creation.

use egui::{CornerRadius, Frame, Margin, RichText, Stroke, Ui, Vec2};
use crate::bsp::discovery::DiscoveredBoard;
use crate::engine::transports::{AdapterKind, DetectedAdapter};
use crate::icons;
use crate::theme::ThemeMode;

pub enum HomeAction {
    None,
    RefreshAdapters,
    SyncFromGithub,
    StartSimulation,
    Connect { transport: usize, port: String, baud: u32 },
    SelectBoard { board_name: String },
    OpenBarefocProject { cfg_path: String },
    OpenBarebootTarget { cfg_path: String },
    OpenBoardCfg {
        cfg_path: Option<String>,
        raw_cfg: Option<String>,
        board_name: String,
    },
    LaunchSetup { board_id: Option<String> },
    LaunchCalibrate,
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

    pub new_project_modal_open: bool,
    pub new_project_is_bareboot: bool,
    pub new_project_name: String,
    pub new_project_chip: String,
    pub new_project_driver: String,
    pub new_project_sensor: String,
    pub new_project_bus: String,
    /// Static 7-bit BareBoot I2C address (`0x08..=0x77`) written to the `BBADDR01` slot.
    pub new_project_static_addr: u8,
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
            new_project_driver: "drv8311".to_string(),
            new_project_sensor: "mt6701_ssi".to_string(),
            new_project_bus: "uart".to_string(),
            new_project_static_addr: 0x20,
        }
    }
}

impl HomeState {
    /// Generates a valid starter `barefoc.cfg` or `bareboot.cfg` from the New Project modal fields.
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
            format!(
                r#"[board]
name: {name}
description: Custom BareFOC Board ({mcu})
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

[motor_driver]
type: {}
pwm_pin: PB5, PA9, PA8
en_pin: PB1, PB0, PA7
sleep_pin: PB15

[sensor motor]
type: {}
bus: SPI2
clk_pin: PA12
data_pin: PA15
cs_pin: !PA11
"#,
                self.new_project_driver, self.new_project_sensor
            )
        }
    }

    /// Renders Stage 1: Connect Your Motor Controller.
    #[allow(clippy::too_many_arguments)]
    pub fn render(
        &mut self,
        ui: &mut Ui,
        theme: &ThemeMode,
        discovered_boards: &[DiscoveredBoard],
        detected_adapters: &[DetectedAdapter],
        selected_board_name: &str,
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
                ui.vertical(|ui| {
                    // Stage Header
                    ui.horizontal_wrapped(|ui| {
                        icons::render_icon(ui, "link", 22.0, theme.primary());
                        ui.add_space(4.0);
                        ui.label(
                            RichText::new("Connect Your Motor Controller")
                                .size(20.0)
                                .strong()
                                .color(text_main),
                        );
                    });
                    ui.add_space(2.0);
                    ui.label(
                        RichText::new("Start immediately with Offline Simulation or connect your physical BareFOC board, then select your board preset.")
                            .size(13.0)
                            .color(text_muted),
                    );
                    ui.add_space(12.0);

                    // Next-step readiness banner when already connected & verified
                    if is_connected && node_verified {
                        Frame::new()
                            .fill(theme.base_200())
                            .stroke(Stroke::new(1.0, theme.success()))
                            .corner_radius(CornerRadius::same(8))
                            .inner_margin(Margin::symmetric(14, 10))
                            .show(ui, |ui| {
                                ui.horizontal_wrapped(|ui| {
                                    icons::render_icon(ui, "check-circle", 18.0, theme.success());
                                    ui.add_space(4.0);
                                    ui.vertical(|ui| {
                                        ui.label(
                                            RichText::new(format!("Connected & verified ({connection_info})"))
                                                .size(13.5)
                                                .strong()
                                                .color(theme.success()),
                                        );
                                        ui.label(
                                            RichText::new("Your actuator is responding. Continue to Board Setup to map drivers & sensors, or jump into Joints & Drive.")
                                                .size(12.0)
                                                .color(text_muted),
                                        );
                                    });
                                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                        let cal_btn = egui::Button::new(
                                            RichText::new("Continue to 3. Board Setup")
                                                .size(13.0)
                                                .strong()
                                                .color(theme.primary_content()),
                                        )
                                        .fill(theme.primary())
                                        .stroke(Stroke::new(1.0, theme.primary()))
                                        .corner_radius(CornerRadius::same(6));
                                        if ui.add_sized([200.0, 36.0], cal_btn).clicked() {
                                            action = HomeAction::LaunchCalibrate;
                                        }

                                        let flash_btn = egui::Button::new(
                                            RichText::new("2. Board & Flash").size(12.5).color(text_main),
                                        )
                                        .fill(theme.base_100())
                                        .stroke(Stroke::new(1.0, theme.base_300()))
                                        .corner_radius(CornerRadius::same(6));
                                        if ui.add_sized([132.0, 36.0], flash_btn).clicked() {
                                            action = HomeAction::LaunchSetup { board_id: None };
                                        }
                                    });
                                });
                            });
                        ui.add_space(12.0);
                    }

                    // Section 1: Two Clear Connection Cards
                    let avail_w = ui.available_width().max(300.0);
                    let two_col = avail_w >= 740.0;
                    if two_col {
                        let col_w = ((avail_w - 12.0) / 2.0).max(260.0);
                        ui.horizontal_top(|ui| {
                            ui.allocate_ui(Vec2::new(col_w, 0.0), |ui| {
                                if let Some(a) = self.render_simulation_card(
                                    ui,
                                    theme,
                                    is_connected && connection_info.to_ascii_lowercase().contains("sim"),
                                ) {
                                    action = a;
                                }
                            });
                            ui.add_space(12.0);
                            ui.allocate_ui(Vec2::new(col_w, 0.0), |ui| {
                                if let Some(a) = self.render_hardware_card(ui, theme, detected_adapters) {
                                    action = a;
                                }
                            });
                        });
                    } else {
                        if let Some(a) = self.render_simulation_card(
                            ui,
                            theme,
                            is_connected && connection_info.to_ascii_lowercase().contains("sim"),
                        ) {
                            action = a;
                        }
                        ui.add_space(10.0);
                        if let Some(a) = self.render_hardware_card(ui, theme, detected_adapters) {
                            action = a;
                        }
                    }

                    ui.add_space(16.0);

                    // Section 2: Board Presets Grid
                    if let Some(a) = self.render_boards_grid(
                        ui,
                        theme,
                        discovered_boards,
                        selected_board_name,
                        github_syncing,
                    ) {
                        action = a;
                    }
                });
            });

        if let Some(a) = self.render_new_project_modal(ui, theme) {
            action = a;
        }

        action
    }

    fn render_simulation_card(
        &mut self,
        ui: &mut Ui,
        theme: &ThemeMode,
        sim_active: bool,
    ) -> Option<HomeAction> {
        let mut action = None;
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();

        Frame::new()
            .fill(theme.base_200())
            .stroke(Stroke::new(
                if sim_active { 1.5 } else { 1.0 },
                if sim_active { theme.primary() } else { theme.base_300() },
            ))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(16))
            .show(ui, |ui| {
                ui.set_min_width(ui.available_width());
                ui.horizontal(|ui| {
                    icons::render_icon(ui, "play", 18.0, theme.primary());
                    ui.add_space(4.0);
                    ui.label(RichText::new("Try Offline Simulation").size(15.0).strong().color(text_main));
                    if sim_active {
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            ui.label(RichText::new("Active").size(12.0).strong().color(theme.success()));
                        });
                    }
                });
                ui.add_space(6.0);
                ui.label(
                    RichText::new("Explore calibration, safe jog, velocity/position drive, oscilloscope, and PID tuning immediately with a virtual BareFOC actuator.")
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
                    if ui.add_sized([180.0, 36.0], btn).clicked() {
                        action = Some(HomeAction::StartSimulation);
                    }

                    if sim_active {
                        let drive_btn = egui::Button::new(
                            RichText::new("Open Joints & Drive").size(12.5).color(text_main),
                        )
                        .fill(theme.base_100())
                        .stroke(Stroke::new(1.0, theme.base_300()))
                        .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([155.0, 36.0], drive_btn).clicked() {
                            action = Some(HomeAction::LaunchStudio);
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
    ) -> Option<HomeAction> {
        let mut action = None;
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();
        let border_subtle = theme.base_300();

        Frame::new()
            .fill(theme.base_200())
            .stroke(Stroke::new(1.0, border_subtle))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(16))
            .show(ui, |ui| {
                ui.set_min_width(ui.available_width());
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
                    let empty_hint = "Browser mode runs Offline Simulation out of the box. For native USB Serial, I2C/I3C, SocketCAN, or SWD probes, run the desktop binary or open Manual Bus Settings below.";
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
    ) -> Option<HomeAction> {
        let mut action = None;
        let bg_card = theme.base_200();
        let border_subtle = theme.base_300();
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();
        let accent_cyan = theme.accent_barefoc();

        ui.vertical(|ui| {
            ui.horizontal_wrapped(|ui| {
                icons::render_icon(ui, "cpu", 18.0, accent_cyan);
                ui.add_space(4.0);
                ui.label(
                    RichText::new("Board Presets")
                        .size(16.0)
                        .strong()
                        .color(text_main),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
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
                    .min_size(Vec2::new(136.0, 32.0));
                    if ui.add_enabled(!github_syncing, sync_btn).clicked() {
                        action = Some(HomeAction::SyncFromGithub);
                    }

                    let new_btn = egui::Button::new(
                        RichText::new("+ Custom Board").size(12.0).strong().color(text_main),
                    )
                    .fill(theme.base_100())
                    .stroke(Stroke::new(1.0, border_subtle))
                    .corner_radius(CornerRadius::same(6))
                    .min_size(Vec2::new(118.0, 32.0));
                    if ui.add(new_btn).clicked() {
                        self.new_project_modal_open = true;
                    }
                });
            });

            ui.label(
                RichText::new("Pick the hardware profile matching your board. Its MCU, pinout, and safety limits automatically configure Stage 2.")
                    .size(12.5)
                    .color(text_muted),
            );
            ui.add_space(10.0);

            if discovered_boards.is_empty() {
                ui.label(RichText::new("Loading board presets...").size(13.0).color(text_muted));
                return;
            }

            let avail_w = ui.available_width().max(260.0);
            let spacing = 10.0;
            let cols = ((avail_w / 320.0).floor() as usize).clamp(1, 3);
            let card_w = ((avail_w - spacing * (cols.saturating_sub(1) as f32)) / cols as f32).max(220.0);

            for row in discovered_boards.chunks(cols) {
                ui.horizontal(|ui| {
                    for entry in row {
                        let cfg = &entry.config;
                        let is_selected = cfg.board.name == selected_board_name;
                        let driver_str = cfg
                            .motor_driver
                            .values()
                            .next()
                            .map(|g| g.driver_type.as_str())
                            .unwrap_or("none");
                        let sensor_str = cfg
                            .primary_sensor()
                            .and_then(|(_, s)| s.sensor_type.as_deref())
                            .unwrap_or("none");
                        let path_str = entry
                            .path
                            .as_ref()
                            .map(|p| p.to_string_lossy().to_string())
                            .unwrap_or_default();

                        Frame::new()
                            .fill(bg_card)
                            .stroke(Stroke::new(
                                if is_selected { 1.5 } else { 1.0 },
                                if is_selected { theme.primary() } else { border_subtle },
                            ))
                            .corner_radius(CornerRadius::same(8))
                            .inner_margin(Margin::same(14))
                            .show(ui, |ui| {
                                ui.set_width((card_w - 30.0).max(180.0));
                                ui.vertical(|ui| {
                                    ui.horizontal_wrapped(|ui| {
                                        ui.label(RichText::new(&cfg.board.name).size(14.5).strong().color(text_main));
                                        ui.label(
                                            RichText::new(&cfg.board.mcu)
                                                .monospace()
                                                .size(11.5)
                                                .color(accent_cyan),
                                        );
                                        if is_selected {
                                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                                ui.label(RichText::new("Selected").size(11.5).strong().color(theme.success()));
                                            });
                                        }
                                    });
                                    ui.add_space(4.0);
                                    ui.label(RichText::new(&cfg.board.description).size(12.0).color(text_muted));
                                    ui.add_space(6.0);
                                    ui.label(
                                        RichText::new(format!(
                                            "{driver_str}  ·  {sensor_str}  ·  {} PP  ·  Max {:.0}V",
                                            cfg.defaults.pole_pairs,
                                            cfg.safety.max_voltage_v
                                        ))
                                        .monospace()
                                        .size(11.5)
                                        .color(text_muted),
                                    );
                                    ui.add_space(10.0);
                                    ui.horizontal_wrapped(|ui| {
                                        let select_label = if is_selected {
                                            "Configure & Flash"
                                        } else {
                                            "Use This Board"
                                        };
                                        let open_btn = egui::Button::new(
                                            RichText::new(select_label)
                                                .size(12.5)
                                                .strong()
                                                .color(if is_selected { theme.primary_content() } else { text_main }),
                                        )
                                        .fill(if is_selected { theme.primary() } else { theme.base_100() })
                                        .stroke(Stroke::new(1.0, if is_selected { theme.primary() } else { border_subtle }))
                                        .corner_radius(CornerRadius::same(6));
                                        if ui.add_sized([124.0, 32.0], open_btn).clicked() {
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
                                            if ui.add_sized([78.0, 32.0], edit_btn).clicked() {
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
                    }
                });
                ui.add_space(8.0);
            }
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
                ui.set_width(360.0);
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
                                    if ui.add(egui::DragValue::new(&mut addr).range(0x08..=0x77).hexadecimal(2, false, true)).changed() {
                                        self.new_project_static_addr = addr as u8;
                                    }
                                    ui.label(RichText::new("7-bit I2C address").size(11.0).color(text_muted));
                                });
                                ui.end_row();
                            }
                        } else {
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
                                    for sens in ["mt6701_ssi", "as5600_i2c", "as5048a_spi", "hall", "sensorless_bemf", "sensorless_ortega", "sensorless_hfi"] {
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
        assert!(!state.new_project_modal_open);
        assert!(!state.new_project_is_bareboot);
        assert!(!state.show_manual_bus);
    }

    #[test]
    fn test_new_project_starter_cfg_generation() {
        let mut state = HomeState::default();
        let foc_cfg = state.generate_starter_cfg();
        assert!(crate::bsp::schema::parse_barefoc_cfg(&foc_cfg).is_ok());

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
