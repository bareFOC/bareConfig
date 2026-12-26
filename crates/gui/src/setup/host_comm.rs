//! Host Communication Setup View.
//!
//! Strictly config-driven view displaying ONLY the host communication interfaces
//! defined in the active board configuration (`[communication.*]`). Transport,
//! protocol, peripheral, pins, and line rates are **compile-time fixed in `.cfg`**
//! (single-owner pin rule); the UI only permits enabling/disabling each bus.

use egui::{RichText, Ui, Vec2};
use crate::icons;
use crate::theme::ThemeMode;
use crate::ui_kit;

/// A single host communication bus loaded from the active board's `.cfg`.
/// All transport and pin fields are immutable at runtime (compile-time fixed).
#[derive(Debug, Clone)]
pub struct ConfiguredHostBus {
    pub name: String,
    /// Lowercase protocol identifier: `uart`, `uart-multibus`, `i2c`, `i3c`, `can`, `usb`.
    pub protocol: String,
    pub peripheral: String,
    pub bootloader: bool,
    pub bitrate: u32,
    pub address: u8,
    pub node_id: u8,
    pub tx_scl_pin: String,
    pub rx_sda_pin: String,
    pub speed_khz: u32,
    /// Runtime UI enable/disable toggle for this configured bus.
    pub enabled: bool,
}

impl ConfiguredHostBus {
    pub fn display_label(&self) -> String {
        let proto = self.protocol.to_ascii_uppercase();
        if self.name.is_empty() {
            proto
        } else {
            format!("{} ({proto})", self.name)
        }
    }
}

#[derive(Debug, Clone)]
pub struct HostCommSettings {
    /// All host communication buses defined in the active board config.
    /// Empty when no `[communication.*]` section is present in the config.
    pub configured_buses: Vec<ConfiguredHostBus>,
    /// Index into `configured_buses` currently selected for `Apply Bus & Connect`.
    pub selected_bus_idx: usize,
    // Active-bus mirror fields consumed by `trigger_apply_bus` & existing callers:
    pub active_bus: usize, // 0 = UART, 1 = I2C/I3C, 2 = CAN, 3 = USB
    pub uart_baud: u32,
    pub uart_tx_pin: String,
    pub uart_rx_pin: String,
    /// `i2c` selects the native static-address target (`bus_i2c` / `host_i2c`);
    /// `i3c` selects the dynamic-address `ENTDAA`/`SETDASA` target.
    pub host_protocol: String,
    /// Hardware instance for the host bus: I2C1/I2C2 or I3C1/I3C2.
    pub host_peripheral: String,
    /// Static 7-bit BareBoot address (`0x08..=0x77`) held in the BBADDR01 slot.
    pub i2c_address: u8,
    pub i2c_scl_pin: String,
    pub i2c_sda_pin: String,
    pub i2c_speed_khz: u32,
    pub can_bitrate: u32,
    pub can_node_id: u8,
    pub can_tx_pin: String,
    pub can_rx_pin: String,
}

impl Default for HostCommSettings {
    fn default() -> Self {
        Self {
            configured_buses: Vec::new(),
            selected_bus_idx: 0,
            active_bus: 0,
            uart_baud: 250000,
            uart_tx_pin: "PB6".to_string(),
            uart_rx_pin: "PB7".to_string(),
            host_protocol: "i2c".to_string(),
            host_peripheral: "I2C1".to_string(),
            i2c_address: 0x30,
            i2c_scl_pin: "PB6".to_string(),
            i2c_sda_pin: "PB7".to_string(),
            i2c_speed_khz: 400,
            can_bitrate: 1000000,
            can_node_id: 1,
            can_tx_pin: "PB9".to_string(),
            can_rx_pin: "PB8".to_string(),
        }
    }
}

impl HostCommSettings {
    /// Returns `true` if at least one configured bus is currently enabled.
    pub fn has_enabled_bus(&self) -> bool {
        self.configured_buses.iter().any(|b| b.enabled)
    }

    /// Synchronize the flat active-bus fields from `configured_buses[selected_bus_idx]`
    /// (falling back to the first enabled bus if the selected one is disabled).
    pub fn sync_active_from_selected(&mut self) {
        let target_idx = self
            .configured_buses
            .get(self.selected_bus_idx)
            .filter(|b| b.enabled)
            .map(|_| self.selected_bus_idx)
            .or_else(|| self.configured_buses.iter().position(|b| b.enabled));

        let Some(idx) = target_idx else {
            return;
        };
        self.selected_bus_idx = idx;
        let bus = &self.configured_buses[idx];
        match bus.protocol.as_str() {
            "i2c" | "i3c" => {
                self.active_bus = 1;
                self.host_protocol = bus.protocol.clone();
                if !bus.peripheral.is_empty() {
                    self.host_peripheral = bus.peripheral.clone();
                }
                self.i2c_address = bus.address;
                self.i2c_scl_pin = bus.tx_scl_pin.clone();
                self.i2c_sda_pin = bus.rx_sda_pin.clone();
                self.i2c_speed_khz = bus.speed_khz;
            }
            "can" => {
                self.active_bus = 2;
                self.can_bitrate = bus.bitrate;
                self.can_node_id = bus.node_id;
                self.can_tx_pin = bus.tx_scl_pin.clone();
                self.can_rx_pin = bus.rx_sda_pin.clone();
            }
            "usb" => {
                self.active_bus = 3;
            }
            _ => {
                self.active_bus = 0;
                self.uart_baud = bus.bitrate;
                self.uart_tx_pin = bus.tx_scl_pin.clone();
                self.uart_rx_pin = bus.rx_sda_pin.clone();
            }
        }
    }
}

pub fn render_host_comm(
    ui: &mut Ui,
    settings: &mut HostCommSettings,
    theme: &ThemeMode,
    col_w: f32,
) {
    let text_main = theme.base_content();
    let text_muted = theme.text_muted();
    let info_color = theme.info();

    if settings.configured_buses.is_empty() {
        ui_kit::section_card_titled(
            ui,
            theme,
            col_w,
            "Host Bus Parameters",
            "Only communication interfaces defined in the board configuration are shown here.",
            |_| {},
            |ui, _inner_w| {
                ui.label(
                    RichText::new(
                        "No host communication interfaces are defined in this board's configuration.",
                    )
                    .size(12.5)
                    .strong()
                    .color(text_main),
                );
                ui.add_space(4.0);
                ui.label(
                    RichText::new(
                        "Add one or more [communication <name>] sections (UART, I2C, I3C, CAN, or USB) \
                         with non-overlapping pins to the board's barefoc.cfg under Boot & Flash -> Config (.cfg). \
                         Slave buses (such as sensors) stay under their respective Hardware Setup sections.",
                    )
                    .size(11.5)
                    .color(text_muted),
                );
            },
        );
        return;
    }

    if settings.selected_bus_idx >= settings.configured_buses.len() {
        settings.selected_bus_idx = 0;
    }

    let mut changed = false;
    let bus_count = settings.configured_buses.len();
    let subtitle = if bus_count == 1 {
        "Transport, peripheral, and pins are compile-time fixed in .cfg (read-only). Toggle Enabled to activate or deactivate this bus."
    } else {
        "Each configured bus owns distinct pins (compile-time fixed in .cfg). Toggle Enabled independently per bus."
    };

    ui_kit::section_card_titled(
        ui,
        theme,
        col_w,
        "Host Bus Parameters",
        subtitle,
        |_| {},
        |ui, inner_w| {
            for idx in 0..bus_count {
                let is_selected = idx == settings.selected_bus_idx;
                let bus = &mut settings.configured_buses[idx];
                let border = if is_selected && bus.enabled {
                    theme.primary()
                } else {
                    theme.base_300()
                };

                egui::Frame::new()
                    .fill(theme.base_100())
                    .stroke(egui::Stroke::new(1.0, border))
                    .corner_radius(egui::CornerRadius::same(ui_kit::BTN_RADIUS))
                    .inner_margin(egui::Margin::same(12))
                    .show(ui, |ui| {
                        ui.set_width((inner_w - 26.0).max(160.0));

                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 8.0;
                            let bus_label = bus.display_label();
                            let label_color = if bus.enabled { text_main } else { text_muted };
                            if ui
                                .checkbox(
                                    &mut bus.enabled,
                                    RichText::new(bus_label)
                                        .size(13.0)
                                        .strong()
                                        .color(label_color),
                                )
                                .changed()
                            {
                                changed = true;
                            }
                            if bus.bootloader {
                                ui.label(
                                    RichText::new("Bootloader")
                                        .size(10.5)
                                        .strong()
                                        .color(info_color),
                                );
                            }
                            ui.label(
                                RichText::new("Locked (.cfg)")
                                    .size(10.5)
                                    .color(text_muted),
                            );
                            if bus_count > 1 && bus.enabled {
                                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                    if ui_kit::compact_button(
                                        ui,
                                        theme,
                                        if is_selected { "Selected" } else { "Select" },
                                        is_selected,
                                    )
                                    .clicked()
                                    {
                                        settings.selected_bus_idx = idx;
                                        changed = true;
                                    }
                                });
                            }
                        });

                        ui.add_space(6.0);
                        ui.separator();
                        ui.add_space(6.0);

                        let val_color = if bus.enabled { text_main } else { text_muted };
                        egui::Grid::new(("host_bus_ro_grid", idx))
                            .num_columns(2)
                            .spacing(Vec2::new(16.0, 4.0))
                            .show(ui, |ui| {
                                ui.label(RichText::new("Protocol:").size(11.5).color(text_muted));
                                let proto_label = match bus.protocol.as_str() {
                                    "i2c" => "I2C (static address)",
                                    "i3c" => "I3C (dynamic address)",
                                    "uart-multibus" => "UART MultiBus",
                                    "uart" => "UART Serial",
                                    "can" => "CAN Bus",
                                    "usb" => "USB Native",
                                    other => other,
                                };
                                ui.label(RichText::new(proto_label).monospace().size(11.5).color(val_color));
                                ui.end_row();

                                if !bus.peripheral.is_empty() {
                                    ui.label(RichText::new("Peripheral:").size(11.5).color(text_muted));
                                    ui.label(RichText::new(&bus.peripheral).monospace().size(11.5).color(val_color));
                                    ui.end_row();
                                }

                                match bus.protocol.as_str() {
                                    "i2c" | "i3c" => {
                                        ui.label(RichText::new("7-bit Address:").size(11.5).color(text_muted));
                                        ui.label(
                                            RichText::new(format!("0x{:02X} (dec: {})", bus.address, bus.address))
                                                .monospace()
                                                .size(11.5)
                                                .color(val_color),
                                        );
                                        ui.end_row();

                                        ui.label(RichText::new("Clock / Data Pins:").size(11.5).color(text_muted));
                                        ui.label(
                                            RichText::new(format!(
                                                "SCL {}  ·  SDA {}",
                                                pin_or_dash(&bus.tx_scl_pin),
                                                pin_or_dash(&bus.rx_sda_pin),
                                            ))
                                            .monospace()
                                            .size(11.5)
                                            .color(val_color),
                                        );
                                        ui.end_row();

                                        ui.label(RichText::new("Clock Speed:").size(11.5).color(text_muted));
                                        ui.label(
                                            RichText::new(format!("{} kHz", bus.speed_khz))
                                                .monospace()
                                                .size(11.5)
                                                .color(val_color),
                                        );
                                        ui.end_row();
                                    }
                                    "can" => {
                                        ui.label(RichText::new("Bitrate:").size(11.5).color(text_muted));
                                        ui.label(
                                            RichText::new(format!("{} bps", bus.bitrate))
                                                .monospace()
                                                .size(11.5)
                                                .color(val_color),
                                        );
                                        ui.end_row();

                                        ui.label(RichText::new("Node ID:").size(11.5).color(text_muted));
                                        ui.label(
                                            RichText::new(format!("{}", bus.node_id))
                                                .monospace()
                                                .size(11.5)
                                                .color(val_color),
                                        );
                                        ui.end_row();

                                        ui.label(RichText::new("TX / RX Pins:").size(11.5).color(text_muted));
                                        ui.label(
                                            RichText::new(format!(
                                                "TX {}  ·  RX {}",
                                                pin_or_dash(&bus.tx_scl_pin),
                                                pin_or_dash(&bus.rx_sda_pin),
                                            ))
                                            .monospace()
                                            .size(11.5)
                                            .color(val_color),
                                        );
                                        ui.end_row();
                                    }
                                    "usb" => {
                                        ui.label(RichText::new("Interface:").size(11.5).color(text_muted));
                                        ui.label(
                                            RichText::new("CDC serial / DFU / RP2350 Picoboot UF2")
                                                .size(11.5)
                                                .color(val_color),
                                        );
                                        ui.end_row();
                                    }
                                    _ => {
                                        ui.label(RichText::new("Baud Rate:").size(11.5).color(text_muted));
                                        ui.label(
                                            RichText::new(format!("{} baud", bus.bitrate))
                                                .monospace()
                                                .size(11.5)
                                                .color(val_color),
                                        );
                                        ui.end_row();

                                        let (a_lbl, b_lbl) = if bus.protocol == "uart-multibus" {
                                            ("DOWN", "UP")
                                        } else {
                                            ("TX", "RX")
                                        };
                                        ui.label(RichText::new("Pins:").size(11.5).color(text_muted));
                                        ui.label(
                                            RichText::new(format!(
                                                "{a_lbl} {}  ·  {b_lbl} {}",
                                                pin_or_dash(&bus.tx_scl_pin),
                                                pin_or_dash(&bus.rx_sda_pin),
                                            ))
                                            .monospace()
                                            .size(11.5)
                                            .color(val_color),
                                        );
                                        ui.end_row();
                                    }
                                }
                            });
                    });

                if idx + 1 < bus_count {
                    ui.add_space(8.0);
                }
            }
        },
    );

    if changed {
        settings.sync_active_from_selected();
    }

    ui.add_space(ui_kit::COL_GAP);

    // Compile-time single-owner pin policy notice
    ui_kit::section_card(ui, theme, col_w, |ui, _inner_w| {
        ui.horizontal_top(|ui| {
            icons::render_icon(ui, "shield-check", 18.0, info_color);
            ui.add_space(6.0);
            ui.vertical(|ui| {
                ui.label(
                    RichText::new("Compile-Time Pin Ownership (.cfg)")
                        .size(12.5)
                        .strong()
                        .color(text_main),
                );
                ui.add_space(2.0);
                ui.label(
                    RichText::new(
                        "Each physical pin belongs to exactly one [communication <name>] transport \
                         at compile time (validated by bare-bsp and bareBoot). To change protocol, \
                         peripheral, or pins, edit Boot & Flash -> Config (.cfg) and rebuild.",
                    )
                    .size(11.5)
                    .color(text_muted),
                );
            });
        });
    });
}

fn pin_or_dash(pin: &str) -> &str {
    let trimmed = pin.trim();
    if trimmed.is_empty() {
        "—"
    } else {
        trimmed
    }
}
