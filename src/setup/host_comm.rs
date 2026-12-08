//! Host Communication Setup View.
//!
//! Configures transport parameters for UART, I2C/I3C, CAN, and USB interfaces.

use egui::{RichText, Ui, Vec2};
use crate::icons;
use crate::theme::ThemeMode;
use crate::ui_kit;

#[derive(Debug, Clone)]
pub struct HostCommSettings {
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

pub fn render_host_comm(
    ui: &mut Ui,
    settings: &mut HostCommSettings,
    theme: &ThemeMode,
    col_w: f32,
) {
    let text_main = theme.base_content();
    let text_muted = theme.text_muted();
    let warning_color = theme.warning();

    ui_kit::section_card_titled(
        ui,
        theme,
        col_w,
        "Host Bus Parameters",
        "Select physical transport and pin mapping. Use Apply Bus & Connect above to switch.",
        |_| {},
        |ui, _inner_w| {
            // Bus Selector Tabs
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing.x = 6.0;
                let buses = ["UART Serial", "I2C / I3C", "CAN Bus", "USB Native"];
                for (idx, name) in buses.iter().enumerate() {
                    if ui_kit::compact_button(ui, theme, name, settings.active_bus == idx).clicked() {
                        settings.active_bus = idx;
                    }
                }
            });

            ui.add_space(10.0);

            match settings.active_bus {
                0 => {
                    egui::Grid::new("uart_settings_grid")
                        .num_columns(2)
                        .spacing(Vec2::new(16.0, 8.0))
                        .show(ui, |ui| {
                            ui.label(RichText::new("Baud Rate:").color(text_muted));
                            egui::ComboBox::from_id_salt("uart_baud_combo")
                                .selected_text(format!("{} baud", settings.uart_baud))
                                .show_ui(ui, |ui| {
                                    for baud in [115200, 250000, 500000, 921600, 1000000, 2000000] {
                                        ui.selectable_value(&mut settings.uart_baud, baud, format!("{baud} baud"));
                                    }
                                });
                            ui.end_row();

                            ui.label(RichText::new("MCU TX Pin:").color(text_muted));
                            ui.add(egui::TextEdit::singleline(&mut settings.uart_tx_pin).desired_width(120.0));
                            ui.end_row();

                            ui.label(RichText::new("MCU RX Pin:").color(text_muted));
                            ui.add(egui::TextEdit::singleline(&mut settings.uart_rx_pin).desired_width(120.0));
                            ui.end_row();
                        });
                }
                1 => {
                    egui::Grid::new("i2c_settings_grid")
                        .num_columns(2)
                        .spacing(Vec2::new(16.0, 8.0))
                        .show(ui, |ui| {
                            ui.label(RichText::new("Protocol:").color(text_muted));
                            egui::ComboBox::from_id_salt("host_protocol_combo")
                                .selected_text(settings.host_protocol.clone())
                                .show_ui(ui, |ui| {
                                    if ui.selectable_value(&mut settings.host_protocol, "i2c".to_string(), "I2C (static address)").clicked() {
                                        if settings.host_peripheral.starts_with("I3C") {
                                            settings.host_peripheral = settings.host_peripheral.replacen("I3C", "I2C", 1);
                                        }
                                    }
                                    if ui.selectable_value(&mut settings.host_protocol, "i3c".to_string(), "I3C (dynamic address)").clicked() {
                                        if settings.host_peripheral.starts_with("I2C") {
                                            settings.host_peripheral = settings.host_peripheral.replacen("I2C", "I3C", 1);
                                        }
                                    }
                                });
                            ui.end_row();

                            ui.label(RichText::new("Peripheral:").color(text_muted));
                            let peripherals: &[&str] = if settings.host_protocol == "i3c" {
                                &["I3C1", "I3C2"]
                            } else {
                                &["I2C1", "I2C2"]
                            };
                            egui::ComboBox::from_id_salt("host_peripheral_combo")
                                .selected_text(settings.host_peripheral.clone())
                                .show_ui(ui, |ui| {
                                    for p in peripherals {
                                        if ui.selectable_value(&mut settings.host_peripheral, (*p).to_string(), *p).clicked() {
                                            if p.ends_with('2') {
                                                settings.i2c_scl_pin = "PB3".to_string();
                                                settings.i2c_sda_pin = "PB4".to_string();
                                            } else {
                                                settings.i2c_scl_pin = "PB6".to_string();
                                                settings.i2c_sda_pin = "PB7".to_string();
                                            }
                                        }
                                    }
                                });
                            ui.end_row();

                            ui.label(RichText::new("7-bit I2C Address:").color(text_muted));
                            ui.horizontal(|ui| {
                                let mut addr_hex = format!("0x{:02X}", settings.i2c_address);
                                if ui.add(egui::TextEdit::singleline(&mut addr_hex).desired_width(80.0)).changed() {
                                    if let Ok(v) = u8::from_str_radix(addr_hex.trim_start_matches("0x").trim_start_matches("0X"), 16) {
                                        settings.i2c_address = if settings.host_protocol == "i2c" { v.clamp(0x08, 0x77) } else { v };
                                    }
                                }
                                ui.label(RichText::new(format!("(dec: {})", settings.i2c_address)).size(11.0).color(text_muted));
                            });
                            ui.end_row();

                            ui.label(RichText::new("Clock SCL Pin:").color(text_muted));
                            ui.add(egui::TextEdit::singleline(&mut settings.i2c_scl_pin).desired_width(120.0));
                            ui.end_row();

                            ui.label(RichText::new("Data SDA Pin:").color(text_muted));
                            ui.add(egui::TextEdit::singleline(&mut settings.i2c_sda_pin).desired_width(120.0));
                            ui.end_row();

                            ui.label(RichText::new("Clock Speed:").color(text_muted));
                            egui::ComboBox::from_id_salt("i2c_speed_combo")
                                .selected_text(format!("{} kHz", settings.i2c_speed_khz))
                                .show_ui(ui, |ui| {
                                    for spd in [100, 400, 1000] {
                                        ui.selectable_value(&mut settings.i2c_speed_khz, spd, format!("{spd} kHz"));
                                    }
                                });
                            ui.end_row();
                        });

                    ui.add_space(8.0);
                    ui.label(
                        RichText::new(
                            "I2C1 / I3C1 use PB6 (SCL) / PB7 (SDA) AF4/AF3; I2C2 / I3C2 use PB3 (SCL) / PB4 (SDA) AF8/AF3. \
                             In native I2C mode the address is provisioned into BareBoot's BBADDR01 flash slot and handed \
                             to BareFOC via SoftResetMailbox before JumpToApp.",
                        )
                        .size(11.0)
                        .color(text_muted),
                    );
                }
                2 => {
                    egui::Grid::new("can_settings_grid")
                        .num_columns(2)
                        .spacing(Vec2::new(16.0, 8.0))
                        .show(ui, |ui| {
                            ui.label(RichText::new("Bitrate:").color(text_muted));
                            egui::ComboBox::from_id_salt("can_bitrate_combo")
                                .selected_text(format!("{} bps", settings.can_bitrate))
                                .show_ui(ui, |ui| {
                                    for br in [250000, 500000, 1000000] {
                                        ui.selectable_value(&mut settings.can_bitrate, br, format!("{br} bps"));
                                    }
                                });
                            ui.end_row();

                            ui.label(RichText::new("Node ID:").color(text_muted));
                            let mut id = settings.can_node_id as i32;
                            if ui.add(egui::DragValue::new(&mut id).range(1..=127)).changed() {
                                settings.can_node_id = id as u8;
                            }
                            ui.end_row();

                            ui.label(RichText::new("CAN TX Pin:").color(text_muted));
                            ui.add(egui::TextEdit::singleline(&mut settings.can_tx_pin).desired_width(120.0));
                            ui.end_row();

                            ui.label(RichText::new("CAN RX Pin:").color(text_muted));
                            ui.add(egui::TextEdit::singleline(&mut settings.can_rx_pin).desired_width(120.0));
                            ui.end_row();
                        });
                }
                _ => {
                    ui.label(RichText::new("USB Native Interface").strong().color(text_main));
                    ui.add_space(4.0);
                    ui.label(
                        RichText::new("Supports direct Katapult CDC serial, DFU, and RP2350 Picoboot UF2.")
                            .size(12.0)
                            .color(text_muted),
                    );
                }
            }
        },
    );

    ui.add_space(ui_kit::COL_GAP);

    // Protocol Synchronization Safety Notice (uniform single-elevation card)
    ui_kit::section_card(ui, theme, col_w, |ui, _inner_w| {
        ui.horizontal_top(|ui| {
            icons::render_icon(ui, "danger-circle", 18.0, warning_color);
            ui.add_space(6.0);
            ui.vertical(|ui| {
                ui.label(
                    RichText::new("Protocol Synchronization Rule")
                        .size(12.5)
                        .strong()
                        .color(warning_color),
                );
                ui.add_space(2.0);
                ui.label(
                    RichText::new(
                        "When switching between UART and I2C/I3C on shared pins (PB6/PB7), \
                         both the Katapult bootloader (Sector 0) and application firmware (Sector 1+) \
                         must be updated together to avoid bus lockouts.",
                    )
                    .size(11.5)
                    .color(text_muted),
                );
            });
        });
    });
}
