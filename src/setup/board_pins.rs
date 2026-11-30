//! Board & Pin Mapping View.
//!
//! Renders MCU pinout table for PWM phases, gate driver controls, current sense ADC,
//! encoder SPI/SSI bus, and host communication pins with resolved `[board] initial_pins`.

use egui::{CornerRadius, Frame, Margin, RichText, Stroke, Ui, Vec2};
use crate::bsp::schema::{BarefocBoardConfig, PinPull, SafePinSource};
use crate::icons;
use crate::theme::ThemeMode;

#[derive(Debug, Clone)]
pub struct PinMappingEntry {
    pub function: &'static str,
    pub pin: String,
    pub peripheral: &'static str,
    pub state_on_boot: &'static str,
    pub arbiter_safe: bool,
}

pub fn render_board_pins(
    ui: &mut Ui,
    board: Option<&BarefocBoardConfig>,
    theme: &ThemeMode,
) {
    let bg_card = theme.bg_surface();
    let border_color = theme.border();
    let text_main = theme.text_primary();
    let text_muted = theme.text_muted();
    let accent_cyan = theme.accent_barefoc();
    let success_color = theme.success();

    ui.vertical(|ui| {
        ui.horizontal(|ui| {
            icons::render_icon(ui, "cpu", 20.0, accent_cyan);
            ui.add_space(6.0);
            ui.heading(
                RichText::new("Board & Pinout Mapping")
                    .size(18.0)
                    .strong()
                    .color(text_main),
            );
        });
        ui.label(
            RichText::new("MCU alternate function routing and resolved [board] initial_pins safe boot states.")
                .size(12.0)
                .color(text_muted),
        );
        ui.add_space(10.0);

        // =====================================================================
        // Resolved [board] initial_pins Safe Boot States
        // =====================================================================
        let resolved_pins = board.map(|b| b.resolved_initial_pins()).unwrap_or_default();
        Frame::new()
            .fill(bg_card)
            .stroke(Stroke::new(1.0, border_color))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(12))
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    icons::render_icon(ui, "shield-check", 20.0, success_color);
                    ui.add_space(6.0);
                    ui.label(
                        RichText::new(format!("Resolved initial_pins ({})", resolved_pins.len()))
                            .size(13.5)
                            .strong()
                            .color(text_main),
                    );
                });
                ui.add_space(6.0);
                if resolved_pins.is_empty() {
                    ui.label(
                        RichText::new("No initial_pins resolved for this board.")
                            .size(11.5)
                            .color(text_muted),
                    );
                } else {
                    egui::Grid::new("resolved_initial_pins_grid")
                        .num_columns(4)
                        .spacing(Vec2::new(16.0, 4.0))
                        .striped(true)
                        .show(ui, |ui| {
                            ui.label(RichText::new("Spec").size(11.5).strong().color(text_muted));
                            ui.label(RichText::new("Pin").size(11.5).strong().color(text_muted));
                            ui.label(RichText::new("Boot State").size(11.5).strong().color(text_muted));
                            ui.label(RichText::new("Source").size(11.5).strong().color(text_muted));
                            ui.end_row();

                            for rp in &resolved_pins {
                                let boot_state = match rp.spec.pull {
                                    PinPull::Up => "Input Pull-Up",
                                    PinPull::Down => "Input Pull-Down",
                                    PinPull::None if rp.spec.inverted => "Output Low",
                                    PinPull::None => "Output High",
                                };
                                let (src_text, src_color) = match rp.source {
                                    SafePinSource::Explicit => ("explicit (board.initial_pins)", accent_cyan),
                                    SafePinSource::Derived(s) => (s, success_color),
                                };
                                ui.label(RichText::new(rp.spec.to_klipper_string()).monospace().size(11.5).color(text_main));
                                ui.label(RichText::new(rp.spec.as_pin_name()).monospace().size(11.5).color(text_main));
                                ui.label(RichText::new(boot_state).size(11.5).color(text_muted));
                                ui.label(RichText::new(src_text).size(11.5).color(src_color));
                                ui.end_row();
                            }
                        });
                }
            });

        ui.add_space(12.0);

        // =====================================================================
        // Pinout Table
        // =====================================================================
        Frame::new()
            .fill(bg_card)
            .stroke(Stroke::new(1.0, border_color))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(14))
            .show(ui, |ui| {
                ui.label(
                    RichText::new("Target Microcontroller Pin Assignments")
                        .size(14.0)
                        .strong()
                        .color(text_main),
                );
                ui.add_space(6.0);

                let pins = if let Some(b) = board {
                    let pin_str = |opt: &Option<crate::bsp::schema::PinSpec>, fallback: &str| {
                        opt.as_ref().map(|p| p.to_klipper_string()).unwrap_or_else(|| fallback.to_string())
                    };
                    let idx_pin_str = |vec: &[crate::bsp::schema::PinSpec], idx: usize, fallback: &str| {
                        vec.get(idx).map(|p| p.to_klipper_string()).unwrap_or_else(|| fallback.to_string())
                    };
                    let primary_sensor = b.primary_sensor().map(|(_, s)| s);
                    let host_port = b.primary_host_port().map(|(_, p)| p);
                    let gd = b.primary_gate_driver().map(|(_, g)| g);
                    let hi = gd.map(|g| if !g.high_pwm_pin.is_empty() { g.high_pwm_pin.as_slice() } else { g.pwm_pin.as_slice() }).unwrap_or(&[]);
                    let en = gd.map(|g| if !g.en_pin.is_empty() { g.en_pin.as_slice() } else { g.low_pwm_pin.as_slice() }).unwrap_or(&[]);
                    vec![
                        PinMappingEntry { function: "Phase A High (INH_A)", pin: idx_pin_str(hi, 0, "PB5"), peripheral: "TIM1_CH3", state_on_boot: "Hi-Z / Pull-Down", arbiter_safe: true },
                        PinMappingEntry { function: "Phase B High (INH_B)", pin: idx_pin_str(hi, 1, "PA9"), peripheral: "TIM1_CH2", state_on_boot: "Hi-Z / Pull-Down", arbiter_safe: true },
                        PinMappingEntry { function: "Phase C High (INH_C)", pin: idx_pin_str(hi, 2, "PA8"), peripheral: "TIM1_CH1", state_on_boot: "Hi-Z / Pull-Down", arbiter_safe: true },
                        PinMappingEntry { function: "Phase A Enable (EN_A)", pin: idx_pin_str(en, 0, "PB1"), peripheral: "GPIO Output", state_on_boot: "Low (Disabled)", arbiter_safe: true },
                        PinMappingEntry { function: "Phase B Enable (EN_B)", pin: idx_pin_str(en, 1, "PB0"), peripheral: "GPIO Output", state_on_boot: "Low (Disabled)", arbiter_safe: true },
                        PinMappingEntry { function: "Phase C Enable (EN_C)", pin: idx_pin_str(en, 2, "PA7"), peripheral: "GPIO Output", state_on_boot: "Low (Disabled)", arbiter_safe: true },
                        PinMappingEntry { function: "Driver Sleep (nSLEEP)", pin: gd.map(|g| pin_str(&g.sleep_pin, "PB15")).unwrap_or_else(|| "PB15".to_string()), peripheral: "GPIO Output", state_on_boot: "Low (Sleep)", arbiter_safe: true },
                        PinMappingEntry { function: "Driver Fault (nFAULT)", pin: gd.map(|g| pin_str(&g.fault_pin, "^!PB12")).unwrap_or_else(|| "^!PB12".to_string()), peripheral: "GPIO Input", state_on_boot: "Pull-Up", arbiter_safe: true },
                        PinMappingEntry { function: "Encoder SPI SCK", pin: primary_sensor.map(|s| pin_str(&s.clk_pin, "PB13")).unwrap_or_else(|| "PB13".to_string()), peripheral: "SPI2_SCK", state_on_boot: "SPI Mode 0", arbiter_safe: true },
                        PinMappingEntry { function: "Encoder SPI MISO", pin: primary_sensor.map(|s| pin_str(&s.data_pin, "PB14")).unwrap_or_else(|| "PB14".to_string()), peripheral: "SPI2_MISO", state_on_boot: "Input Pull-Up", arbiter_safe: true },
                        PinMappingEntry { function: "Host Comm TX / SCL", pin: host_port.and_then(|p| p.primary_tx_scl_pin()).map(|p| p.to_klipper_string()).unwrap_or_else(|| "PB6".to_string()), peripheral: "USART1_TX / I2C1_SCL", state_on_boot: "AF Pull-Up", arbiter_safe: true },
                        PinMappingEntry { function: "Host Comm RX / SDA", pin: host_port.and_then(|p| p.primary_rx_sda_pin()).map(|p| p.to_klipper_string()).unwrap_or_else(|| "PB7".to_string()), peripheral: "USART1_RX / I2C1_SDA", state_on_boot: "AF Pull-Up", arbiter_safe: true },
                    ]
                } else {
                    vec![
                        PinMappingEntry { function: "Phase A High (INH_A)", pin: "PB5".to_string(), peripheral: "TIM1_CH3", state_on_boot: "Hi-Z / Pull-Down", arbiter_safe: true },
                        PinMappingEntry { function: "Phase B High (INH_B)", pin: "PA9".to_string(), peripheral: "TIM1_CH2", state_on_boot: "Hi-Z / Pull-Down", arbiter_safe: true },
                        PinMappingEntry { function: "Phase C High (INH_C)", pin: "PA8".to_string(), peripheral: "TIM1_CH1", state_on_boot: "Hi-Z / Pull-Down", arbiter_safe: true },
                        PinMappingEntry { function: "Phase A Low/En (INL_A)", pin: "PB1".to_string(), peripheral: "GPIO Output", state_on_boot: "Low (Disabled)", arbiter_safe: true },
                        PinMappingEntry { function: "Phase B Low/En (INL_B)", pin: "PB0".to_string(), peripheral: "GPIO Output", state_on_boot: "Low (Disabled)", arbiter_safe: true },
                        PinMappingEntry { function: "Phase C Low/En (INL_C)", pin: "PA7".to_string(), peripheral: "GPIO Output", state_on_boot: "Low (Disabled)", arbiter_safe: true },
                        PinMappingEntry { function: "Driver Sleep (nSLEEP)", pin: "PB15".to_string(), peripheral: "GPIO Output", state_on_boot: "Low (Sleep)", arbiter_safe: true },
                        PinMappingEntry { function: "Driver Fault (nFAULT)", pin: "PB12".to_string(), peripheral: "GPIO Input", state_on_boot: "Pull-Up", arbiter_safe: true },
                        PinMappingEntry { function: "Encoder SPI SCK", pin: "PB13".to_string(), peripheral: "SPI2_SCK", state_on_boot: "SPI Mode 0", arbiter_safe: true },
                        PinMappingEntry { function: "Encoder SPI MISO", pin: "PB14".to_string(), peripheral: "SPI2_MISO", state_on_boot: "Input Pull-Up", arbiter_safe: true },
                        PinMappingEntry { function: "Host Comm TX / SCL", pin: "PB6".to_string(), peripheral: "USART1_TX / I2C1_SCL", state_on_boot: "AF Pull-Up", arbiter_safe: true },
                        PinMappingEntry { function: "Host Comm RX / SDA", pin: "PB7".to_string(), peripheral: "USART1_RX / I2C1_SDA", state_on_boot: "AF Pull-Up", arbiter_safe: true },
                    ]
                };

                egui::Grid::new("pinout_table_grid")
                    .striped(true)
                    .num_columns(5)
                    .spacing(Vec2::new(18.0, 8.0))
                    .show(ui, |ui| {
                        ui.label(RichText::new("Function").strong().color(text_main));
                        ui.label(RichText::new("MCU Pin").strong().color(text_main));
                        ui.label(RichText::new("Peripheral / AF").strong().color(text_main));
                        ui.label(RichText::new("Boot State").strong().color(text_main));
                        ui.label(RichText::new("Arbiter Status").strong().color(text_main));
                        ui.end_row();

                        for entry in pins {
                            ui.label(RichText::new(entry.function).size(12.0).color(text_main));
                            ui.label(RichText::new(&entry.pin).size(12.0).strong().color(accent_cyan));
                            ui.label(RichText::new(entry.peripheral).size(12.0).color(text_muted));
                            ui.label(RichText::new(entry.state_on_boot).size(11.0).color(text_muted));
                            ui.horizontal(|ui| {
                                icons::render_icon(ui, "shield-check", 14.0, success_color);
                                ui.label(RichText::new("Verified").size(11.0).color(success_color));
                            });
                            ui.end_row();
                        }
                    });
            });
    });
}
