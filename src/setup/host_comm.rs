//! Host Communication Setup View.
//!
//! Configures transport parameters for UART, I2C/I3C, CAN, and USB interfaces.

use egui::{Color32, CornerRadius, Frame, Margin, RichText, Stroke, Ui, Vec2};
use crate::icons;
use crate::theme::ThemeMode;

#[derive(Debug, Clone)]
pub struct HostCommSettings {
    pub active_bus: usize, // 0 = UART, 1 = I2C, 2 = CAN, 3 = USB
    pub uart_baud: u32,
    pub uart_tx_pin: String,
    pub uart_rx_pin: String,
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
) {
    let bg_card = theme.bg_surface();
    let border_color = theme.border();
    let text_main = theme.text_primary();
    let text_muted = theme.text_muted();
    let accent_cyan = theme.accent_barefoc();
    let warning_color = theme.warning();

    ui.vertical(|ui| {
        ui.horizontal(|ui| {
            icons::render_icon(ui, "link", 20.0, accent_cyan);
            ui.add_space(6.0);
            ui.heading(
                RichText::new("Host Communication Bus Configuration")
                    .size(18.0)
                    .strong()
                    .color(text_main),
            );
        });
        ui.label(
            RichText::new("Configure physical transport parameters and protocol synchronization contracts.")
                .size(12.0)
                .color(text_muted),
        );
        ui.add_space(10.0);

        // Protocol Synchronization Safety Notice
        Frame::new()
            .fill(bg_card)
            .stroke(Stroke::new(1.0, border_color))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(12))
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    icons::render_icon(ui, "danger-circle", 20.0, warning_color);
                    ui.add_space(8.0);
                    ui.vertical(|ui| {
                        ui.label(
                            RichText::new("Protocol Synchronization Rule:")
                                .size(12.0)
                                .strong()
                                .color(warning_color),
                        );
                        ui.label(
                            RichText::new(
                                "When switching between UART and I2C/I3C on shared pins (PB6/PB7), \
                                 both the Katapult bootloader (Sector 0) and application firmware (Sector 1+) \
                                 must be updated together to avoid bus lockouts.",
                            )
                            .size(11.0)
                            .color(text_muted),
                        );
                    });
                });
            });

        ui.add_space(12.0);

        // Bus Selector Tabs
        ui.horizontal(|ui| {
            let buses = ["UART Serial", "I2C / I3C", "CAN Bus", "USB Native"];
            for (idx, name) in buses.iter().enumerate() {
                let active = settings.active_bus == idx;
                let btn = egui::Button::new(
                    RichText::new(*name)
                        .size(12.0)
                        .strong()
                        .color(if active { Color32::WHITE } else { text_muted }),
                )
                .fill(if active { theme.primary() } else { bg_card })
                .stroke(Stroke::new(1.0, border_color))
                .corner_radius(CornerRadius::same(6));

                if ui.add(btn).clicked() {
                    settings.active_bus = idx;
                }
            }
        });

        ui.add_space(8.0);

        // Active Bus Parameter Card
        Frame::new()
            .fill(bg_card)
            .stroke(Stroke::new(1.0, border_color))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(14))
            .show(ui, |ui| {
                match settings.active_bus {
                    0 => {
                        ui.label(RichText::new("UART Serial Configuration").strong().color(text_main));
                        ui.add_space(6.0);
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
                                ui.text_edit_singleline(&mut settings.uart_tx_pin);
                                ui.end_row();

                                ui.label(RichText::new("MCU RX Pin:").color(text_muted));
                                ui.text_edit_singleline(&mut settings.uart_rx_pin);
                                ui.end_row();
                            });
                    }
                    1 => {
                        ui.label(RichText::new("I2C / I3C Bus Configuration").strong().color(text_main));
                        ui.add_space(6.0);
                        egui::Grid::new("i2c_settings_grid")
                            .num_columns(2)
                            .spacing(Vec2::new(16.0, 8.0))
                            .show(ui, |ui| {
                                ui.label(RichText::new("7-bit I2C Address:").color(text_muted));
                                ui.horizontal(|ui| {
                                    let mut addr_hex = format!("0x{:02X}", settings.i2c_address);
                                    if ui.text_edit_singleline(&mut addr_hex).changed() {
                                        if let Ok(v) = u8::from_str_radix(addr_hex.trim_start_matches("0x").trim_start_matches("0X"), 16) {
                                            settings.i2c_address = v;
                                        }
                                    }
                                    ui.label(RichText::new(format!("(dec: {})", settings.i2c_address)).size(11.0).color(text_muted));
                                });
                                ui.end_row();

                                ui.label(RichText::new("Clock SCL Pin:").color(text_muted));
                                ui.text_edit_singleline(&mut settings.i2c_scl_pin);
                                ui.end_row();

                                ui.label(RichText::new("Data SDA Pin:").color(text_muted));
                                ui.text_edit_singleline(&mut settings.i2c_sda_pin);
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
                    }
                    2 => {
                        ui.label(RichText::new("CAN Bus Configuration").strong().color(text_main));
                        ui.add_space(6.0);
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
                                ui.text_edit_singleline(&mut settings.can_tx_pin);
                                ui.end_row();

                                ui.label(RichText::new("CAN RX Pin:").color(text_muted));
                                ui.text_edit_singleline(&mut settings.can_rx_pin);
                                ui.end_row();
                            });
                    }
                    _ => {
                        ui.label(RichText::new("USB Native Interface").strong().color(text_main));
                        ui.add_space(6.0);
                        ui.label(RichText::new("Supports direct Katapult CDC serial, DFU, and RP2350 Picoboot UF2.").size(12.0).color(text_muted));
                    }
                }
            });
    });
}
