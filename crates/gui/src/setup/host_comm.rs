//! Communication Setup View.
//!
//! Strictly config-driven view organized into three sections:
//! - **Host Bus**: buses assigned to host communication (`target` / `both`).
//! - **Sensor Bus**: buses assigned to sensor/slave communication (`master`).
//! - **Available Buses**: unconfigured buses ready to assign to Host, Sensor, or leave unconfigured.

use egui::{RichText, Ui, Vec2};
use crate::theme::ThemeMode;
use crate::ui_kit;

/// Assignment role for a board communication bus.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum BusRole {
    /// Assigned to the board's host communication link.
    Host,
    /// Assigned to a sensor / slave peripheral bus.
    Sensor,
    /// Unconfigured / available bus.
    #[default]
    Unconfigured,
}

impl BusRole {
    pub const fn label(self) -> &'static str {
        match self {
            BusRole::Host => "Host Bus",
            BusRole::Sensor => "Sensor Bus",
            BusRole::Unconfigured => "Unconfigured",
        }
    }
}

/// A single communication bus loaded from the active board's `.cfg`.
/// All transport and pin fields are immutable at runtime (compile-time fixed).
#[derive(Debug, Clone)]
pub struct ConfiguredHostBus {
    pub name: String,
    /// Lowercase protocol identifier: `uart`, `uart-multibus`, `uart-single-wire`, `rs485`, `i2c`, `i3c`, `spi`, `can`, `usb`.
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
    /// Current assignment: Host Bus, Sensor Bus, or Unconfigured.
    pub role: BusRole,
}

impl ConfiguredHostBus {
    pub fn display_label(&self) -> String {
        let periph = self.peripheral.trim();
        if !periph.is_empty() {
            periph.to_string()
        } else {
            self.protocol.to_ascii_uppercase()
        }
    }
}

#[derive(Debug, Clone)]
pub struct HostCommSettings {
    /// All communication buses defined in the active board config.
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
    /// Returns `true` if at least one Host Bus is currently enabled.
    pub fn has_enabled_bus(&self) -> bool {
        self.configured_buses
            .iter()
            .any(|b| b.role == BusRole::Host && b.enabled)
    }

    /// Synchronize the flat active-bus fields from the selected enabled Host Bus
    /// (falling back to the first enabled Host Bus if needed).
    pub fn sync_active_from_selected(&mut self) {
        let target_idx = self
            .configured_buses
            .get(self.selected_bus_idx)
            .filter(|b| b.role == BusRole::Host && b.enabled)
            .map(|_| self.selected_bus_idx)
            .or_else(|| {
                self.configured_buses
                    .iter()
                    .position(|b| b.role == BusRole::Host && b.enabled)
            });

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
) -> Option<u32> {
    if settings.selected_bus_idx >= settings.configured_buses.len() {
        settings.selected_bus_idx = 0;
    }

    let mut changed = false;
    let mut new_sensor_freq_hz: Option<u32> = None;
    let host_indices: Vec<usize> = settings
        .configured_buses
        .iter()
        .enumerate()
        .filter(|(_, b)| b.role == BusRole::Host)
        .map(|(i, _)| i)
        .collect();
    let sensor_indices: Vec<usize> = settings
        .configured_buses
        .iter()
        .enumerate()
        .filter(|(_, b)| b.role == BusRole::Sensor)
        .map(|(i, _)| i)
        .collect();
    let avail_indices: Vec<usize> = settings
        .configured_buses
        .iter()
        .enumerate()
        .filter(|(_, b)| b.role == BusRole::Unconfigured)
        .map(|(i, _)| i)
        .collect();

    // 1. Host Bus section
    render_bus_section(
        ui,
        settings,
        theme,
        col_w,
        "Host Bus",
        "Read-only — initialized from board .cfg at boot.",
        "No host bus assigned. Assign one from Available Buses below or add a [communication <name>] section in .cfg.",
        &host_indices,
        false,
        &mut changed,
        &mut new_sensor_freq_hz,
    );

    ui.add_space(ui_kit::COL_GAP);

    // 2. Sensor Bus section
    render_bus_section(
        ui,
        settings,
        theme,
        col_w,
        "Sensor Bus",
        "Clock speed is live-configurable via SensorBusFreqHz.",
        "No sensor bus assigned. Assign one from Available Buses below or define a master bus in .cfg.",
        &sensor_indices,
        false,
        &mut changed,
        &mut new_sensor_freq_hz,
    );

    ui.add_space(ui_kit::COL_GAP);

    // 3. Available (unconfigured) Buses section
    render_bus_section(
        ui,
        settings,
        theme,
        col_w,
        "Available Buses",
        "Unconfigured buses. Assign any bus to Host Bus, Sensor Bus, or leave it unconfigured.",
        "No unconfigured buses available.",
        &avail_indices,
        false,
        &mut changed,
        &mut new_sensor_freq_hz,
    );

    if changed {
        settings.sync_active_from_selected();
    }
    new_sensor_freq_hz
}

#[allow(clippy::too_many_arguments)]
fn render_bus_section(
    ui: &mut Ui,
    settings: &mut HostCommSettings,
    theme: &ThemeMode,
    col_w: f32,
    title: &str,
    subtitle: &str,
    empty_msg: &str,
    indices: &[usize],
    allow_host_select: bool,
    changed: &mut bool,
    new_sensor_freq_hz: &mut Option<u32>,
) {
    let text_main = theme.base_content();
    let text_muted = theme.text_muted();
    let info_color = theme.info();
    let enabled_count = indices
        .iter()
        .filter(|&&i| settings.configured_buses[i].enabled)
        .count();

    ui_kit::section_card_titled(
        ui,
        theme,
        col_w,
        title,
        subtitle,
        |_| {},
        |ui, inner_w| {
            if indices.is_empty() {
                ui.label(RichText::new(empty_msg).size(11.5).color(text_muted));
                return;
            }

            for (pos, &idx) in indices.iter().enumerate() {
                let is_selected = allow_host_select && idx == settings.selected_bus_idx;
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
                            if bus.bootloader {
                                bus.enabled = true;
                                bus.role = BusRole::Host;
                                ui.add_enabled(
                                    false,
                                    egui::Checkbox::new(
                                        &mut bus.enabled,
                                        RichText::new(bus_label)
                                            .size(13.0)
                                            .strong()
                                            .color(text_main),
                                    ),
                                )
                                .on_disabled_hover_text(
                                    "Bootloader transport is fixed and cannot be disabled at runtime.",
                                );
                                ui.label(
                                    RichText::new("Bootloader")
                                        .size(10.5)
                                        .strong()
                                        .color(info_color),
                                );
                            } else if bus.role == BusRole::Unconfigured {
                                ui.label(
                                    RichText::new(bus_label)
                                        .size(13.0)
                                        .strong()
                                        .color(text_main),
                                );
                            } else if ui
                                .checkbox(
                                    &mut bus.enabled,
                                    RichText::new(bus_label)
                                        .size(13.0)
                                        .strong()
                                        .color(label_color),
                                )
                                .changed()
                            {
                                *changed = true;
                            }

                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                ui.spacing_mut().item_spacing.x = 6.0;
                                if !bus.bootloader {
                                    egui::ComboBox::from_id_salt(("bus_role_cb", idx))
                                        .selected_text(match bus.role {
                                            BusRole::Host => "Host",
                                            BusRole::Sensor => "Sensor",
                                            BusRole::Unconfigured => "Assign…",
                                        })
                                        .width(88.0)
                                        .show_ui(ui, |ui| {
                                            for role in [
                                                BusRole::Host,
                                                BusRole::Sensor,
                                                BusRole::Unconfigured,
                                            ] {
                                                if ui
                                                    .selectable_value(
                                                        &mut bus.role,
                                                        role,
                                                        role.label(),
                                                    )
                                                    .changed()
                                                {
                                                    if role != BusRole::Unconfigured {
                                                        bus.enabled = true;
                                                    }
                                                    *changed = true;
                                                }
                                            }
                                        });
                                }

                                if allow_host_select && enabled_count > 1 && bus.enabled {
                                    if ui_kit::compact_button(
                                        ui,
                                        theme,
                                        if is_selected { "Selected" } else { "Select" },
                                        is_selected,
                                    )
                                    .clicked()
                                    {
                                        settings.selected_bus_idx = idx;
                                        *changed = true;
                                    }
                                }
                            });
                        });

                        ui.add_space(6.0);
                        ui.separator();
                        ui.add_space(6.0);

                        let val_color = if bus.enabled || bus.role == BusRole::Unconfigured {
                            text_main
                        } else {
                            text_muted
                        };
                        egui::Grid::new(("bus_ro_grid", title, idx))
                            .num_columns(2)
                            .spacing(Vec2::new(16.0, 4.0))
                            .show(ui, |ui| {
                                ui.label(RichText::new("Protocol:").size(11.5).color(text_muted));
                                let proto_label = match bus.protocol.as_str() {
                                    "i2c" => "I2C (static address)",
                                    "i3c" => "I3C (dynamic address)",
                                    "spi" => "SPI",
                                    "uart-multibus" => "UART MultiBus (2-wire split)",
                                    "uart-single-wire" => "UART Single-Wire (half-duplex)",
                                    "rs485" => "RS-485 (half-duplex DE)",
                                    "uart" => "UART Serial (full-duplex)",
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
                                        if bus.role == BusRole::Host {
                                            ui.label(RichText::new("7-bit Address:").size(11.5).color(text_muted));
                                            if bus.bootloader {
                                                ui.label(
                                                    RichText::new(format!("0x{:02X} (dec: {})", bus.address, bus.address))
                                                        .monospace()
                                                        .size(11.5)
                                                        .color(val_color),
                                                );
                                            } else {
                                                ui.horizontal(|ui| {
                                                    let mut addr_hex = format!("0x{:02X}", bus.address);
                                                    if ui
                                                        .add(egui::TextEdit::singleline(&mut addr_hex).desired_width(68.0))
                                                        .changed()
                                                    {
                                                        if let Ok(v) = u8::from_str_radix(
                                                            addr_hex.trim_start_matches("0x").trim_start_matches("0X"),
                                                            16,
                                                        ) {
                                                            bus.address = if bus.protocol == "i2c" {
                                                                v.clamp(0x08, 0x77)
                                                            } else {
                                                                v
                                                            };
                                                            *changed = true;
                                                        }
                                                    }
                                                    ui.label(
                                                        RichText::new(format!("(dec: {})", bus.address))
                                                            .size(11.0)
                                                            .color(text_muted),
                                                    );
                                                });
                                            }
                                            ui.end_row();
                                        }

                                        ui.label(RichText::new("Pins:").size(11.5).color(text_muted));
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
                                        if bus.role == BusRole::Sensor {
                                            egui::ComboBox::from_id_salt(("bus_i2c_spd", title, idx))
                                                .selected_text(format!("{} kHz", bus.speed_khz))
                                                .width(104.0)
                                                .show_ui(ui, |ui| {
                                                    for spd in [100u32, 400, 1000] {
                                                        if ui
                                                            .selectable_value(&mut bus.speed_khz, spd, format!("{spd} kHz"))
                                                            .changed()
                                                        {
                                                            bus.bitrate = spd * 1000;
                                                            *new_sensor_freq_hz = Some(bus.bitrate);
                                                            *changed = true;
                                                        }
                                                    }
                                                });
                                        } else {
                                            ui.label(
                                                RichText::new(format!("{} kHz", bus.speed_khz))
                                                    .monospace()
                                                    .size(11.5)
                                                    .color(val_color),
                                            );
                                        }
                                        ui.end_row();
                                    }
                                    "spi" => {
                                        ui.label(RichText::new("Pins:").size(11.5).color(text_muted));
                                        ui.label(
                                            RichText::new(format!(
                                                "{}  ·  {}",
                                                pin_or_dash(&bus.tx_scl_pin),
                                                pin_or_dash(&bus.rx_sda_pin),
                                            ))
                                            .monospace()
                                            .size(11.5)
                                            .color(val_color),
                                        );
                                        ui.end_row();

                                        ui.label(RichText::new("Clock Speed:").size(11.5).color(text_muted));
                                        if bus.role == BusRole::Sensor {
                                            egui::ComboBox::from_id_salt(("bus_spi_spd", title, idx))
                                                .selected_text(format_spi_hz(bus.bitrate))
                                                .width(104.0)
                                                .show_ui(ui, |ui| {
                                                    for hz in [500_000u32, 1_000_000, 2_000_000, 4_000_000, 8_000_000, 10_000_000] {
                                                        if ui
                                                            .selectable_value(&mut bus.bitrate, hz, format_spi_hz(hz))
                                                            .changed()
                                                        {
                                                            *new_sensor_freq_hz = Some(hz);
                                                            *changed = true;
                                                        }
                                                    }
                                                });
                                        } else {
                                            ui.label(
                                                RichText::new(format_spi_hz(bus.bitrate))
                                                    .monospace()
                                                    .size(11.5)
                                                    .color(val_color),
                                            );
                                        }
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

                                        ui.label(RichText::new("Pins:").size(11.5).color(text_muted));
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
                                            RichText::new("Native USB")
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

                                        ui.label(RichText::new("Pins:").size(11.5).color(text_muted));
                                        let pins_text = if bus.protocol == "uart-single-wire" && bus.rx_sda_pin.is_empty() {
                                            format!("{}", pin_or_dash(&bus.tx_scl_pin))
                                        } else {
                                            format!(
                                                "TX {}  ·  RX {}",
                                                pin_or_dash(&bus.tx_scl_pin),
                                                pin_or_dash(&bus.rx_sda_pin),
                                            )
                                        };
                                        ui.label(
                                            RichText::new(pins_text)
                                            .monospace()
                                            .size(11.5)
                                            .color(val_color),
                                        );
                                        ui.end_row();
                                    }
                                }
                            });
                    });

                if pos + 1 < indices.len() {
                    ui.add_space(8.0);
                }
            }
        },
    );
}

fn pin_or_dash(pin: &str) -> &str {
    let trimmed = pin.trim();
    if trimmed.is_empty() {
        "—"
    } else {
        trimmed
    }
}

fn format_spi_hz(hz: u32) -> String {
    if hz >= 1_000_000 && hz % 1_000_000 == 0 {
        format!("{} MHz", hz / 1_000_000)
    } else if hz >= 1_000 {
        format!("{} kHz", hz / 1_000)
    } else {
        format!("{hz} Hz")
    }
}
