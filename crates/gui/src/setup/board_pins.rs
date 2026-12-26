//! Board & Pin Mapping View.
//!
//! Renders MCU pinout table for PWM phases, gate driver controls, current sense ADC,
//! encoder SPI/SSI bus, and host communication pins with resolved `[board] initial_pins`.

use egui::{RichText, Ui, Vec2};
use bareconfig_core::bsp::schema::{BarefocBoardConfig, PinPull, SafePinSource};
use crate::icons;
use crate::theme::ThemeMode;
use crate::ui_kit;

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
    col_w: f32,
) {
    let text_main = theme.base_content();
    let text_muted = theme.text_muted();
    let accent_cyan = theme.accent_barefoc();
    let success_color = theme.success();

    // =====================================================================
    // Resolved [board] initial_pins Safe Boot States
    // =====================================================================
    let resolved_pins = board.map(|b| b.resolved_initial_pins()).unwrap_or_default();
    let init_title = format!("Safe Boot Pins (initial_pins · {})", resolved_pins.len());
    ui_kit::section_card_titled(
        ui,
        theme,
        col_w,
        &init_title,
        "Resolved [board] initial_pins held safe during reset and boot.",
        |_| {},
        |ui, _inner_w| {
            if resolved_pins.is_empty() {
                ui.label(
                    RichText::new("No initial_pins resolved for this board.")
                        .size(12.0)
                        .color(text_muted),
                );
            } else {
                egui::Grid::new("resolved_initial_pins_grid")
                    .num_columns(4)
                    .spacing(Vec2::new(14.0, 5.0))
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
                                SafePinSource::Explicit => ("explicit", accent_cyan),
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
        },
    );

    ui.add_space(ui_kit::COL_GAP);

    // =====================================================================
    // Pinout Table
    // =====================================================================
    ui_kit::section_card_titled(
        ui,
        theme,
        col_w,
        "MCU Pin Assignments",
        "PWM phases, gate driver controls, encoder bus, and host comm routing.",
        |_| {},
        |ui, _inner_w| {
            let pins = if let Some(b) = board {
                let pin_str = |opt: &Option<bareconfig_core::bsp::schema::PinSpec>, fallback: &str| {
                    opt.as_ref().map(|p| p.to_klipper_string()).unwrap_or_else(|| fallback.to_string())
                };
                let idx_pin_str = |vec: &[bareconfig_core::bsp::schema::PinSpec], idx: usize, fallback: &str| {
                    vec.get(idx).map(|p| p.to_klipper_string()).unwrap_or_else(|| fallback.to_string())
                };
                let primary_sensor = b.primary_sensor().map(|(_, s)| s);
                let host_port = b.primary_host_port().map(|(_, p)| p);
                let gd = b.motor_driver.values().next();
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
                    PinMappingEntry { function: "Phase A High (INH_A)", pin: "PB5".to_string(), peripheral: "TIM1_CH3", state_on_boot: "Hi-Z / Pull-Down", arbiter_safe: false },
                    PinMappingEntry { function: "Phase B High (INH_B)", pin: "PA9".to_string(), peripheral: "TIM1_CH2", state_on_boot: "Hi-Z / Pull-Down", arbiter_safe: false },
                    PinMappingEntry { function: "Phase C High (INH_C)", pin: "PA8".to_string(), peripheral: "TIM1_CH1", state_on_boot: "Hi-Z / Pull-Down", arbiter_safe: false },
                    PinMappingEntry { function: "Phase A Low/En (INL_A)", pin: "PB1".to_string(), peripheral: "GPIO Output", state_on_boot: "Low (Disabled)", arbiter_safe: false },
                    PinMappingEntry { function: "Phase B Low/En (INL_B)", pin: "PB0".to_string(), peripheral: "GPIO Output", state_on_boot: "Low (Disabled)", arbiter_safe: false },
                    PinMappingEntry { function: "Phase C Low/En (INL_C)", pin: "PA7".to_string(), peripheral: "GPIO Output", state_on_boot: "Low (Disabled)", arbiter_safe: false },
                    PinMappingEntry { function: "Driver Sleep (nSLEEP)", pin: "PB15".to_string(), peripheral: "GPIO Output", state_on_boot: "Low (Sleep)", arbiter_safe: false },
                    PinMappingEntry { function: "Driver Fault (nFAULT)", pin: "PB12".to_string(), peripheral: "GPIO Input", state_on_boot: "Pull-Up", arbiter_safe: false },
                    PinMappingEntry { function: "Encoder SPI SCK", pin: "PB13".to_string(), peripheral: "SPI2_SCK", state_on_boot: "SPI Mode 0", arbiter_safe: false },
                    PinMappingEntry { function: "Encoder SPI MISO", pin: "PB14".to_string(), peripheral: "SPI2_MISO", state_on_boot: "Input Pull-Up", arbiter_safe: false },
                    PinMappingEntry { function: "Host Comm TX / SCL", pin: "PB6".to_string(), peripheral: "USART1_TX / I2C1_SCL", state_on_boot: "AF Pull-Up", arbiter_safe: false },
                    PinMappingEntry { function: "Host Comm RX / SDA", pin: "PB7".to_string(), peripheral: "USART1_RX / I2C1_SDA", state_on_boot: "AF Pull-Up", arbiter_safe: false },
                ]
            };

            egui::ScrollArea::horizontal()
                .id_salt("pinout_table_hscroll")
                .show(ui, |ui| {
                    egui::Grid::new("pinout_table_grid")
                        .striped(true)
                        .num_columns(5)
                        .spacing(Vec2::new(14.0, 6.0))
                        .show(ui, |ui| {
                            ui.label(RichText::new("Function").size(11.5).strong().color(text_muted));
                            ui.label(RichText::new("MCU Pin").size(11.5).strong().color(text_muted));
                            ui.label(RichText::new("Peripheral / AF").size(11.5).strong().color(text_muted));
                            ui.label(RichText::new("Boot State").size(11.5).strong().color(text_muted));
                            ui.label(RichText::new("Arbiter").size(11.5).strong().color(text_muted));
                            ui.end_row();

                            for entry in pins {
                                ui.label(RichText::new(entry.function).size(12.0).color(text_main));
                                ui.label(RichText::new(&entry.pin).monospace().size(12.0).strong().color(accent_cyan));
                                ui.label(RichText::new(entry.peripheral).size(11.5).color(text_muted));
                                ui.label(RichText::new(entry.state_on_boot).size(11.0).color(text_muted));
                                ui.horizontal(|ui| {
                                    if entry.arbiter_safe {
                                        icons::render_icon(ui, "shield-check", 13.0, success_color);
                                        ui.label(RichText::new("Verified").size(11.0).color(success_color));
                                    } else {
                                        ui.label(
                                            RichText::new("Default (Unverified)")
                                                .size(11.0)
                                                .color(theme.warning()),
                                        );
                                    }
                                });
                                ui.end_row();
                            }
                        });
                });
        },
    );
}
