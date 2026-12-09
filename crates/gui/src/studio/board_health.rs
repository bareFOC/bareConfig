//! Board Health & Utilities workspace (Board Tools).
//!
//! Surfacing firmware health, diagnostics, and board-level commands:
//! - Active Faults (`REG_HARDWARE_ERROR_STATUS`, `REG_HARDWARE_ERROR_STATUS_EXT`, `REG_FAULT_HISTORY`)
//! - Live Power, Thermal & RTOS Profiling (`Bus V/A/W`, `Energy Wh`, `MOSFET/MCU/Motor °C`, `Loop µs`, `Jitter µs`, `CPU %`, `Watchdog`, `Hours`, `Revs`)
//! - Hardware Capabilities (`REG_HARDWARE_CAPABILITIES` bitmask)
//! - Board Utilities: Identify LED (`REG_LED`), Save NVM (`CommitSector15Nvm`), guarded 2-step Reboot to BareBoot (`REG_REBOOT_CMD = 0xF0`) & Warm Reboot (`0x01`), Raw Protocol Frame Sender (`SendRawFrame`).

use egui::{CornerRadius, Frame, Margin, RichText, Stroke, Ui};

use bareconfig_core::engine::registers;
use bareconfig_core::engine::worker::{TelemetryData, WorkerCommand, WorkerHandles};
use crate::theme::ThemeMode;
use crate::ui_kit;

pub struct BoardHealthState {
    pub table_bytes: Vec<u8>,
    pub led_on: bool,
    pub confirm_bootloader_reboot: bool,
    pub confirm_warm_reboot: bool,
    pub raw_frame_hex: String,
    pub utility_status: String,
    pub utility_status_is_err: bool,

    // Live telemetry mirror (updated continuously even between full Control Table reads)
    pub bus_voltage_v: f32,
    pub bus_current_a: f32,
    pub temp_mosfet_c: f32,
    pub last_error_code: u16,
}

impl Default for BoardHealthState {
    fn default() -> Self {
        Self {
            table_bytes: vec![0u8; registers::CONTROL_TABLE_SIZE],
            led_on: false,
            confirm_bootloader_reboot: false,
            confirm_warm_reboot: false,
            raw_frame_hex: "FF FF FD 00 01 03 00 01 19 4E".to_string(),
            utility_status: String::new(),
            utility_status_is_err: false,
            bus_voltage_v: 12.0,
            bus_current_a: 0.0,
            temp_mosfet_c: 34.0,
            last_error_code: 0,
        }
    }
}

impl BoardHealthState {
    pub fn sync_from_control_table(&mut self, table: &[u8]) {
        self.table_bytes = table.to_vec();
        if let Some(&led) = table.get(registers::REG_LED as usize) {
            self.led_on = led != 0;
        }
        self.last_error_code = read_u16(table, registers::REG_HARDWARE_ERROR_STATUS as usize);
    }

    pub fn update_from_telemetry(&mut self, data: &TelemetryData) {
        self.bus_voltage_v = data.bus_voltage;
        self.bus_current_a = data.bus_current;
        self.temp_mosfet_c = data.temp_mosfet;
        let mcu_addr = registers::REG_PRESENT_TEMP_MCU as usize;
        if data.temp_mcu > 0.1 && mcu_addr + 4 <= self.table_bytes.len() {
            self.table_bytes[mcu_addr..mcu_addr + 4].copy_from_slice(&data.temp_mcu.to_le_bytes());
        }
    }
}

fn read_u8(table: &[u8], addr: usize) -> u8 {
    table.get(addr).copied().unwrap_or(0)
}

fn read_u16(table: &[u8], addr: usize) -> u16 {
    if addr + 2 <= table.len() {
        u16::from_le_bytes([table[addr], table[addr + 1]])
    } else {
        0
    }
}

fn read_u32(table: &[u8], addr: usize) -> u32 {
    if addr + 4 <= table.len() {
        u32::from_le_bytes([table[addr], table[addr + 1], table[addr + 2], table[addr + 3]])
    } else {
        0
    }
}

fn read_f32(table: &[u8], addr: usize) -> f32 {
    if addr + 4 <= table.len() {
        f32::from_le_bytes([table[addr], table[addr + 1], table[addr + 2], table[addr + 3]])
    } else {
        0.0
    }
}

fn read_f64(table: &[u8], addr: usize) -> f64 {
    if addr + 8 <= table.len() {
        let mut buf = [0u8; 8];
        buf.copy_from_slice(&table[addr..addr + 8]);
        f64::from_le_bytes(buf)
    } else {
        0.0
    }
}

fn decode_active_faults(err: u16, ext: u32) -> Vec<(&'static str, &'static str)> {
    let mut out = Vec::new();
    let base_flags: &[(u16, &str, &str)] = &[
        (registers::error_flags::OVERCURRENT, "OVERCURRENT", "Motor current exceeded limit; outputs disarmed"),
        (registers::error_flags::OVERHEAT, "OVERHEAT", "Thermal limit tripped; outputs shut down"),
        (registers::error_flags::OVERVOLTAGE, "OVERVOLTAGE", "DC bus voltage exceeded MaxBusVoltage"),
        (registers::error_flags::UNDERVOLTAGE, "UNDERVOLTAGE", "DC bus voltage dropped below MinBusVoltage"),
        (registers::error_flags::POSITION_LIMIT, "POSITION_LIMIT", "Target exceeded soft position bounds"),
        (registers::error_flags::VELOCITY_LIMIT, "VELOCITY_LIMIT", "Velocity exceeded safety ceiling"),
        (registers::error_flags::DRIVER_FAULT, "DRIVER_FAULT", "Hardware gate-driver bridge fault asserted"),
        (registers::error_flags::FLASH_CORRUPT, "FLASH_CORRUPT", "NVM header CRC32 invalid; defaults loaded"),
        (registers::error_flags::OVERHEAT_MOSFET, "OVERHEAT_MOSFET", "Power inverter MOSFET stage over-temp"),
        (registers::error_flags::OVERHEAT_MOTOR, "OVERHEAT_MOTOR", "Motor stator windings over-temp"),
        (registers::error_flags::OVERHEAT_MCU, "OVERHEAT_MCU", "MCU silicon over-temp"),
        (registers::error_flags::STALL, "STALL", "Rotor stalled under sustained drive effort"),
        (registers::error_flags::SENSOR_FAULT, "SENSOR_FAULT", "Encoder disconnected, CRC error, or magnet fault"),
        (registers::error_flags::COMM_TIMEOUT, "COMM_TIMEOUT", "Host bus watchdog expired"),
        (registers::error_flags::DESYNC, "DESYNC", "Stepper following-error desync exceeded threshold"),
    ];
    for &(mask, name, desc) in base_flags {
        if (err & mask) != 0 {
            out.push((name, desc));
        }
    }

    let ext_flags: &[(u32, &str, &str)] = &[
        (registers::ERR_EXT_STALL_DETECTED, "EXT_STALL_DETECTED", "Extended stall detector tripped"),
        (registers::ERR_EXT_BUS_WATCHDOG, "EXT_BUS_WATCHDOG", "Extended host watchdog timeout"),
        (registers::ERR_EXT_SENSOR_LOSS, "EXT_SENSOR_LOSS", "Extended encoder link loss"),
        (registers::ERR_EXT_MAGNET_FAULT, "EXT_MAGNET_FAULT", "Magnetic encoder field out of range"),
        (registers::ERR_EXT_PHASE_OPEN, "EXT_PHASE_OPEN", "Open motor phase continuity detected"),
    ];
    for &(mask, name, desc) in ext_flags {
        if (ext & mask) != 0 {
            out.push((name, desc));
        }
    }
    out
}

fn parse_hex_bytes(input: &str) -> Result<Vec<u8>, String> {
    let cleaned = input.replace(',', " ").replace("0x", " ").replace("0X", " ");
    let tokens: Vec<&str> = cleaned.split_whitespace().collect();
    if tokens.is_empty() {
        return Err("Enter one or more space-separated hex bytes (e.g. FF FF FD 00 01).".to_string());
    }
    let mut bytes = Vec::with_capacity(tokens.len());
    for tok in tokens {
        let val = u8::from_str_radix(tok, 16)
            .map_err(|_| format!("Invalid hex byte '{tok}'"))?;
        bytes.push(val);
    }
    Ok(bytes)
}

pub fn render_board_health(
    state: &mut BoardHealthState,
    ui: &mut Ui,
    worker: &WorkerHandles,
    theme: &ThemeMode,
    node_id: u8,
) {
    let content_w = ui.available_width().max(320.0);
    let status_banner = if state.utility_status.is_empty() {
        None
    } else {
        Some((
            state.utility_status.as_str(),
            if state.utility_status_is_err {
                theme.error()
            } else {
                theme.success()
            },
        ))
    };

    let mut do_refresh = false;
    let mut do_save_nvm = false;

    ui_kit::workspace_header(
        ui,
        theme,
        content_w,
        "shield-check",
        &format!("Board Health & Utilities · Node #{node_id}"),
        "Inspect active hardware faults, power/thermal/RTOS telemetry, capabilities, and board commands.",
        status_banner,
        |ui| {
            if ui_kit::primary_button(ui, theme, "Refresh Diagnostics", true).clicked() {
                do_refresh = true;
            }
            if ui_kit::secondary_button(ui, theme, "Save NVM", true).clicked() {
                do_save_nvm = true;
            }
        },
    );

    if do_refresh {
        worker.send(WorkerCommand::ReadControlTable { node_id });
        state.utility_status = format!("Requested fresh 512B control table from Node #{node_id}");
        state.utility_status_is_err = false;
    }
    if do_save_nvm {
        worker.send(WorkerCommand::CommitSector15Nvm { node_id });
        state.utility_status = format!("Committed runtime configuration to flash NVM on Node #{node_id}");
        state.utility_status_is_err = false;
    }

    ui.add_space(ui_kit::COL_GAP);

    egui::ScrollArea::vertical()
        .id_salt("board_health_scroll")
        .auto_shrink([false, false])
        .show(ui, |ui| {
            let avail_w = (ui.available_width() - 4.0).max(280.0);
            ui.set_max_width(avail_w);

            ui_kit::two_column_split_with(
                ui,
                avail_w,
                0.55,
                state,
                |st, ui, left_w| {
                    render_faults_card(st, ui, theme, left_w);
                    ui.add_space(ui_kit::COL_GAP);
                    render_telemetry_rtos_card(st, ui, theme, left_w);
                },
                |st, ui, right_w| {
                    render_utilities_card(st, ui, worker, theme, node_id, right_w);
                    ui.add_space(ui_kit::COL_GAP);
                    render_capabilities_card(st, ui, theme, right_w);
                    ui.add_space(ui_kit::COL_GAP);
                    render_raw_frame_card(st, ui, worker, theme, right_w);
                },
            );
        });
}

fn render_faults_card(
    state: &BoardHealthState,
    ui: &mut Ui,
    theme: &ThemeMode,
    outer_w: f32,
) {
    let table_err = read_u16(&state.table_bytes, registers::REG_HARDWARE_ERROR_STATUS as usize);
    let active_err = state.last_error_code | table_err;
    let active_ext = read_u32(&state.table_bytes, registers::REG_HARDWARE_ERROR_STATUS_EXT as usize);
    let faults = decode_active_faults(active_err, active_ext);

    let (status_lbl, status_col) = if faults.is_empty() {
        ("NOMINAL", theme.success())
    } else {
        ("FAULT ACTIVE", theme.error())
    };

    ui_kit::section_card_titled(
        ui,
        theme,
        outer_w,
        "Active Faults & History",
        "HardwareErrorStatus (0x140), Extended Faults (0x1D8), and 4-slot Fault History FIFO (0x1E8).",
        |ui| {
            ui.label(
                RichText::new(status_lbl)
                    .monospace()
                    .size(11.5)
                    .strong()
                    .color(status_col),
            );
        },
        |ui, _inner_w| {
            if faults.is_empty() {
                Frame::new()
                    .fill(theme.base_100())
                    .stroke(Stroke::new(1.0, theme.success().gamma_multiply(0.45)))
                    .corner_radius(CornerRadius::same(ui_kit::BTN_RADIUS))
                    .inner_margin(Margin::symmetric(12, 10))
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            crate::icons::render_icon(ui, "check-circle", 16.0, theme.success());
                            ui.label(
                                RichText::new("Nominal — No active hardware or safety faults")
                                    .size(12.5)
                                    .strong()
                                    .color(theme.success()),
                            );
                        });
                    });
            } else {
                for (name, desc) in &faults {
                    Frame::new()
                        .fill(theme.base_100())
                        .stroke(Stroke::new(1.0, theme.error().gamma_multiply(0.55)))
                        .corner_radius(CornerRadius::same(ui_kit::BTN_RADIUS))
                        .inner_margin(Margin::symmetric(10, 7))
                        .show(ui, |ui| {
                            ui.horizontal_wrapped(|ui| {
                                ui.label(
                                    RichText::new(*name)
                                        .monospace()
                                        .size(11.5)
                                        .strong()
                                        .color(theme.error()),
                                );
                                ui.label(
                                    RichText::new(*desc)
                                        .size(11.5)
                                        .color(theme.base_content()),
                                );
                            });
                        });
                    ui.add_space(4.0);
                }
            }

            ui.add_space(10.0);
            ui.horizontal_wrapped(|ui| {
                ui.label(
                    RichText::new(format!(
                        "Error Mask: 0x{active_err:04X}   ·   Ext Mask: 0x{active_ext:08X}"
                    ))
                    .monospace()
                    .size(11.0)
                    .color(theme.text_muted()),
                );
            });

            // Decode 4 x 4-byte records from REG_FAULT_HISTORY (0x1E8..0x1F8)
            let hist_base = registers::REG_FAULT_HISTORY as usize;
            let mut entries = Vec::new();
            for slot in 0..4 {
                let offset = hist_base + slot * 4;
                let raw = read_u32(&state.table_bytes, offset);
                if raw != 0 {
                    let code = (raw & 0xFFFF) as u16;
                    let stamp = (raw >> 16) as u16;
                    entries.push((slot, code, stamp));
                }
            }

            ui.add_space(10.0);
            ui.separator();
            ui.add_space(8.0);
            ui.label(
                RichText::new("Fault History FIFO (4 Records)")
                    .size(12.0)
                    .strong()
                    .color(theme.base_content()),
            );
            ui.add_space(4.0);
            if entries.is_empty() {
                ui.label(
                    RichText::new("No historical faults recorded in non-volatile FIFO.")
                        .size(11.5)
                        .color(theme.text_muted()),
                );
            } else {
                for (slot, code, stamp) in entries {
                    let names: Vec<&str> = decode_active_faults(code, 0)
                        .into_iter()
                        .map(|(n, _)| n)
                        .collect();
                    let label = if names.is_empty() {
                        format!("Code 0x{code:04X}")
                    } else {
                        names.join(", ")
                    };
                    ui.label(
                        RichText::new(format!("#{slot} · 0x{code:04X} ({label}) · t={stamp}"))
                            .monospace()
                            .size(11.5)
                            .color(theme.warning()),
                    );
                }
            }
        },
    );
}

fn render_telemetry_rtos_card(
    state: &BoardHealthState,
    ui: &mut Ui,
    theme: &ThemeMode,
    outer_w: f32,
) {
    let t = &state.table_bytes;
    let tbl_bus_v = read_f32(t, registers::REG_PRESENT_BUS_VOLTAGE as usize);
    let bus_v = if tbl_bus_v > 0.1 { tbl_bus_v } else { state.bus_voltage_v };
    let tbl_bus_i = read_f32(t, registers::REG_PRESENT_BUS_CURRENT as usize);
    let bus_i = if tbl_bus_i.abs() > 0.0001 { tbl_bus_i } else { state.bus_current_a };
    let tbl_bus_w = read_f32(t, registers::REG_PRESENT_BUS_POWER as usize);
    let bus_w = if tbl_bus_w.abs() > 0.0001 { tbl_bus_w } else { bus_v * bus_i };
    let energy_wh = read_f32(t, registers::REG_ACCUMULATED_ENERGY as usize);

    let tbl_temp_mosfet = read_u16(t, registers::REG_PRESENT_TEMPERATURE as usize) as f32;
    let temp_mosfet = if tbl_temp_mosfet > 0.5 { tbl_temp_mosfet } else { state.temp_mosfet_c };
    let temp_mcu = read_f32(t, registers::REG_PRESENT_TEMP_MCU as usize);
    let temp_motor = read_f32(t, registers::REG_PRESENT_TEMP_MOTOR as usize);

    let loop_us = read_u16(t, registers::REG_LOOP_TIME_US as usize);
    let jitter_us = read_u16(t, registers::REG_MAX_LOOP_JITTER_US as usize);
    let cpu_pct = read_u8(t, registers::REG_CPU_LOAD_PCT as usize);
    let wd_timeout = read_u16(t, registers::REG_WATCHDOG_TIMEOUT_MS as usize);
    let wd_left = read_u16(t, registers::REG_WATCHDOG_TIME_LEFT_MS as usize);
    let op_hours = read_f32(t, registers::REG_TOTAL_OPERATING_HOURS as usize);
    let total_revs = read_f64(t, registers::REG_TOTAL_REVOLUTIONS as usize);

    ui_kit::section_card_titled(
        ui,
        theme,
        outer_w,
        "Power, Thermal & RTOS Profiling",
        "Live power stage measurements, thermal channels, FOC loop timing, and lifetime counters.",
        |_| {},
        |ui, _inner_w| {
            egui::Grid::new("board_health_telemetry_grid")
                .num_columns(2)
                .spacing([24.0, 7.0])
                .show(ui, |ui| {
                    let rows: &[(&str, String)] = &[
                        ("DC Bus Voltage", format!("{bus_v:.2} V")),
                        ("DC Bus Current", format!("{bus_i:+.2} A")),
                        ("DC Bus Power", format!("{bus_w:.1} W")),
                        ("Accumulated Energy", format!("{energy_wh:.3} Wh")),
                        ("MOSFET Temperature", format!("{temp_mosfet:.1} °C")),
                        ("MCU Silicon Temp", if temp_mcu > 0.1 { format!("{temp_mcu:.1} °C") } else { "—".to_string() }),
                        ("Motor Stator Temp", if temp_motor > 0.1 { format!("{temp_motor:.1} °C") } else { "—".to_string() }),
                        ("FOC Loop Execution", if loop_us > 0 { format!("{loop_us} µs") } else { "—".to_string() }),
                        ("Max Loop Jitter", if jitter_us > 0 { format!("{jitter_us} µs") } else { "—".to_string() }),
                        ("RTOS CPU Load", if cpu_pct > 0 { format!("{cpu_pct} %") } else { "—".to_string() }),
                        ("Host Watchdog", if wd_timeout > 0 { format!("{wd_left} / {wd_timeout} ms") } else { "Disabled (0 ms)".to_string() }),
                        ("Operating Time", format!("{op_hours:.2} h")),
                        ("Lifetime Revolutions", format!("{total_revs:.1} rev")),
                    ];
                    for (label, val) in rows {
                        ui.label(RichText::new(*label).size(12.0).color(theme.text_muted()));
                        ui.label(
                            RichText::new(val)
                                .monospace()
                                .size(12.0)
                                .strong()
                                .color(theme.base_content()),
                        );
                        ui.end_row();
                    }
                });
        },
    );
}

fn render_utilities_card(
    state: &mut BoardHealthState,
    ui: &mut Ui,
    worker: &WorkerHandles,
    theme: &ThemeMode,
    node_id: u8,
    outer_w: f32,
) {
    ui_kit::section_card_titled(
        ui,
        theme,
        outer_w,
        "Board Utilities",
        "Locate hardware on the bus, persist NVM settings, or reboot into BareBoot DFU mode.",
        |_| {},
        |ui, _inner_w| {
            // Identify LED toggle
            ui.horizontal_wrapped(|ui| {
                let led_label = if state.led_on {
                    "Identify LED: ON"
                } else {
                    "Identify LED: OFF"
                };
                if ui_kit::compact_button(ui, theme, led_label, state.led_on).clicked() {
                    state.led_on = !state.led_on;
                    let val = if state.led_on { 1u8 } else { 0u8 };
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::REG_LED,
                        data: vec![val],
                    });
                    state.utility_status = format!(
                        "Set Identify LED {} on Node #{node_id} (REG_LED = {val})",
                        if state.led_on { "ON" } else { "OFF" }
                    );
                    state.utility_status_is_err = false;
                }
                ui.label(
                    RichText::new("Toggles REG_LED (0x120) to locate the physical board.")
                        .size(11.5)
                        .color(theme.text_muted()),
                );
            });

            ui.add_space(12.0);
            ui.separator();
            ui.add_space(10.0);

            // Guarded 2-step Reboot to Bootloader (0xF0)
            ui.label(
                RichText::new("Bootloader & Reset Controls")
                    .size(12.5)
                    .strong()
                    .color(theme.base_content()),
            );
            ui.add_space(6.0);

            if state.confirm_bootloader_reboot {
                ui.label(
                    RichText::new(format!(
                        "Confirm rebooting Node #{node_id} into BareBoot bootloader (REG_REBOOT_CMD = 0xF0)? Motor torque will immediately drop."
                    ))
                    .size(11.5)
                    .color(theme.warning()),
                );
                ui.add_space(4.0);
                ui.horizontal_wrapped(|ui| {
                    if ui_kit::danger_button(ui, theme, "Confirm Reboot to BareBoot", true).clicked() {
                        state.confirm_bootloader_reboot = false;
                        worker.send(WorkerCommand::WriteRegister {
                            node_id,
                            address: registers::REG_REBOOT_CMD,
                            data: vec![0xF0],
                        });
                        state.utility_status =
                            format!("Sent Reboot-to-Bootloader (0xF0) to Node #{node_id}");
                        state.utility_status_is_err = false;
                    }
                    if ui_kit::secondary_button(ui, theme, "Cancel", true).clicked() {
                        state.confirm_bootloader_reboot = false;
                    }
                });
            } else if state.confirm_warm_reboot {
                ui.label(
                    RichText::new(format!(
                        "Confirm warm-rebooting Node #{node_id} firmware (REG_REBOOT_CMD = 0x01)?"
                    ))
                    .size(11.5)
                    .color(theme.warning()),
                );
                ui.add_space(4.0);
                ui.horizontal_wrapped(|ui| {
                    if ui_kit::danger_button(ui, theme, "Confirm Warm Reboot", true).clicked() {
                        state.confirm_warm_reboot = false;
                        worker.send(WorkerCommand::WriteRegister {
                            node_id,
                            address: registers::REG_REBOOT_CMD,
                            data: vec![0x01],
                        });
                        state.utility_status =
                            format!("Sent Warm Reboot (0x01) to Node #{node_id}");
                        state.utility_status_is_err = false;
                    }
                    if ui_kit::secondary_button(ui, theme, "Cancel", true).clicked() {
                        state.confirm_warm_reboot = false;
                    }
                });
            } else {
                ui.horizontal_wrapped(|ui| {
                    if ui_kit::secondary_button(ui, theme, "Reboot to BareBoot", true).clicked() {
                        state.confirm_bootloader_reboot = true;
                        state.confirm_warm_reboot = false;
                    }
                    if ui_kit::secondary_button(ui, theme, "Warm Reboot", true).clicked() {
                        state.confirm_warm_reboot = true;
                        state.confirm_bootloader_reboot = false;
                    }
                });
            }
        },
    );
}

fn render_capabilities_card(
    state: &BoardHealthState,
    ui: &mut Ui,
    theme: &ThemeMode,
    outer_w: f32,
) {
    let caps = read_u32(&state.table_bytes, registers::REG_HARDWARE_CAPABILITIES as usize);
    let items: &[(u32, &str)] = &[
        (registers::CAP_CURRENT_SENSE, "Phase Current Sensing"),
        (registers::CAP_DUAL_ENCODER, "Dual-Encoder Support"),
        (registers::CAP_TEMPERATURE, "Temperature Telemetry"),
        (registers::CAP_BRAKE_CHOPPER, "Brake Chopper Stage"),
        (registers::CAP_MAGNETIC_DIAGNOSTICS, "Magnetic Field Diagnostics"),
        (registers::CAP_POWER_TELEMETRY, "DC Bus Power Telemetry"),
        (registers::CAP_WATCHDOG, "Host Bus Watchdog"),
        (registers::CAP_RTOS_PROFILING, "RTOS Loop Profiling"),
    ];

    ui_kit::section_card_titled(
        ui,
        theme,
        outer_w,
        "Hardware Capabilities",
        &format!("REG_HARDWARE_CAPABILITIES (0x1F8) = 0x{caps:08X}"),
        |_| {},
        |ui, _inner_w| {
            egui::Grid::new("board_health_caps_grid")
                .num_columns(2)
                .spacing([20.0, 5.0])
                .show(ui, |ui| {
                    for &(bit, name) in items {
                        let supported = (caps & bit) != 0;
                        ui.label(RichText::new(name).size(12.0).color(theme.base_content()));
                        ui.label(
                            RichText::new(if supported { "Supported" } else { "Not Fitted" })
                                .monospace()
                                .size(11.5)
                                .strong()
                                .color(if supported {
                                    theme.success()
                                } else {
                                    theme.text_muted()
                                }),
                        );
                        ui.end_row();
                    }
                });
        },
    );
}

fn render_raw_frame_card(
    state: &mut BoardHealthState,
    ui: &mut Ui,
    worker: &WorkerHandles,
    theme: &ThemeMode,
    outer_w: f32,
) {
    ui_kit::section_card_titled(
        ui,
        theme,
        outer_w,
        "Raw Protocol Frame",
        "Transmit raw Dynamixel 2.0 / BareFOC bytes directly over the active transport.",
        |_| {},
        |ui, inner_w| {
            ui.add(
                egui::TextEdit::singleline(&mut state.raw_frame_hex)
                    .font(egui::TextStyle::Monospace)
                    .hint_text("FF FF FD 00 01 03 00 01 19 4E")
                    .desired_width((inner_w - 8.0).max(160.0)),
            );
            ui.add_space(8.0);
            ui.horizontal_wrapped(|ui| {
                if ui_kit::primary_button(ui, theme, "Send Raw Frame", true).clicked() {
                    match parse_hex_bytes(&state.raw_frame_hex) {
                        Ok(bytes) => {
                            let len = bytes.len();
                            worker.send(WorkerCommand::SendRawFrame { frame: bytes });
                            state.utility_status =
                                format!("Transmitted {len}-byte raw frame (check Bus Sniffer)");
                            state.utility_status_is_err = false;
                        }
                        Err(err) => {
                            state.utility_status = err;
                            state.utility_status_is_err = true;
                        }
                    }
                }
                if ui_kit::compact_button(ui, theme, "Ping #1", false).clicked() {
                    state.raw_frame_hex = "FF FF FD 00 01 03 00 01 19 4E".to_string();
                }
            });
        },
    );
}
