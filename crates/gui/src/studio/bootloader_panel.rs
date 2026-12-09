//! Standalone BareBoot Configurator panel reading and editing bareboot.cfg.

use std::collections::BTreeMap;
use egui::{Color32, RichText, Ui};
use bareconfig_core::bsp::schema::{
    parse_bareboot_cfg, serialize_bareboot_cfg, BarebootCfgConfig, BoardInfo, BootloaderConfig,
    CommunicationPortConfig, RawMemoryLayout,
};
use bareconfig_core::engine::worker::{WorkerCommand, WorkerHandles};

pub struct BootloaderPanelState {
    pub config: BarebootCfgConfig,
    pub config_path: String,
    pub status_message: String,
}

impl Default for BootloaderPanelState {
    fn default() -> Self {
        Self {
            config: BarebootCfgConfig {
                board: BoardInfo {
                    name: "custom-stm32h503".to_string(),
                    description: String::new(),
                    mcu: "stm32h503kb".to_string(),
                    family: "stm32h503".to_string(),
                    system_clock_hz: 250_000_000,
                    universal_led: None,
                    power_led: None,
                    warning_led: None,
                    comm_led: None,
                    initial_pins: Vec::new(),
                    vbus_adc_peripheral: None,
                    vbus_adc_pin: None,
                    vbus_divider_scale: None,
                },
                memory: RawMemoryLayout {
                    flash_origin: Some(0x0800_0000),
                    flash_size: Some(131_072),
                    ram_origin: Some(0x2000_0000),
                    ram_size: Some(32_768),
                    app_origin: Some(0x0800_2000),
                    ..Default::default()
                },
                communication: BTreeMap::from([(
                    "host".to_string(),
                    CommunicationPortConfig {
                        protocol: "uart".to_string(),
                        role: "target".to_string(),
                        bootloader: true,
                        bitrate: Some(250_000),
                        address: Some(0x30),
                        ..Default::default()
                    },
                )]),
                bootloader: BootloaderConfig::default(),
            },
            config_path: "bareboot.cfg".to_string(),
            status_message: "Ready to configure custom target.".to_string(),
        }
    }
}

pub fn render_bootloader_panel(
    state: &mut BootloaderPanelState,
    ui: &mut Ui,
    worker: &WorkerHandles,
) {
    ui.heading("Standalone BareBoot Configurator");
    ui.label("Configure, customize, and deploy BareBoot / Katapult bootloaders for any custom or third-party target.");
    ui.add_space(8.0);

    egui::Frame::group(ui.style()).show(ui, |ui| {
        ui.horizontal(|ui| {
            ui.label("Config File Path:");
            ui.text_edit_singleline(&mut state.config_path);
            if ui.button("Load").clicked() {
                if let Ok(text) = std::fs::read_to_string(&state.config_path) {
                    if let Ok(loaded) = parse_bareboot_cfg(&text) {
                        state.config = loaded;
                        state.status_message = format!("Loaded {}", state.config_path);
                    } else {
                        state.status_message = "Failed to parse bareboot.cfg".to_string();
                    }
                } else {
                    state.status_message = format!("File not found: {}", state.config_path);
                }
            }
        });
    });

    ui.add_space(8.0);

    egui::Frame::group(ui.style()).show(ui, |ui| {
        ui.label(RichText::new("Target Microcontroller & Memory:").strong());

        ui.horizontal(|ui| {
            ui.label("Family / Target:");
            ui.text_edit_singleline(&mut state.config.board.family);
        });

        ui.horizontal(|ui| {
            ui.label("Exact MCU:");
            ui.text_edit_singleline(&mut state.config.board.mcu);
        });

        ui.horizontal(|ui| {
            ui.label("System Clock (Hz):");
            ui.add(egui::DragValue::new(&mut state.config.board.system_clock_hz).speed(1_000_000));
        });

        ui.horizontal(|ui| {
            ui.label("Flash Size (Bytes):");
            let mut flash = state.config.memory.flash_size.unwrap_or(131_072);
            if ui.add(egui::DragValue::new(&mut flash).speed(1024)).changed() {
                state.config.memory.flash_size = Some(flash);
            }
            ui.label(format!("({} KB)", flash / 1024));
        });

        ui.horizontal(|ui| {
            ui.label("RAM Size (Bytes):");
            let mut ram = state.config.memory.ram_size.unwrap_or(32_768);
            if ui.add(egui::DragValue::new(&mut ram).speed(1024)).changed() {
                state.config.memory.ram_size = Some(ram);
            }
            ui.label(format!("({} KB)", ram / 1024));
        });

        ui.horizontal(|ui| {
            ui.label("Application Origin Address:");
            let mut base = state.config.memory.app_origin.unwrap_or(0x0800_2000);
            if ui.add(egui::DragValue::new(&mut base).hexadecimal(8, false, true)).changed() {
                state.config.memory.app_origin = Some(base);
            }
        });
    });

    ui.add_space(8.0);

    egui::Frame::group(ui.style()).show(ui, |ui| {
        ui.label(RichText::new("Bootloader Communication & Window:").strong());

        let host_port = state
            .config
            .communication
            .entry("host".to_string())
            .or_insert_with(|| CommunicationPortConfig {
                protocol: "uart".to_string(),
                role: "target".to_string(),
                bootloader: true,
                bitrate: Some(250_000),
                ..Default::default()
            });

        ui.horizontal(|ui| {
            ui.label("Transport Protocol:");
            let mut transport_str = host_port.protocol.clone();
            egui::ComboBox::from_id_salt("boot_transport_combo")
                .selected_text(&transport_str)
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut transport_str, "uart".to_string(), "UART / Serial");
                    ui.selectable_value(&mut transport_str, "i2c".to_string(), "I2C Bus");
                    ui.selectable_value(&mut transport_str, "i3c".to_string(), "I3C Bus");
                    ui.selectable_value(&mut transport_str, "can".to_string(), "CAN Bus");
                    ui.selectable_value(&mut transport_str, "usb".to_string(), "USB DFU / CDC");
                });
            if matches!(transport_str.as_str(), "i2c" | "i3c") {
                let instance = host_port
                    .peripheral
                    .as_deref()
                    .filter(|p| p.starts_with("I2C") || p.starts_with("I3C"))
                    .filter(|p| p.ends_with('1'))
                    .map_or("2", |_| "1");
                host_port.peripheral = Some(format!(
                    "{}{instance}",
                    if transport_str == "i2c" { "I2C" } else { "I3C" }
                ));
            }
            host_port.protocol = transport_str;
        });

        if host_port.protocol == "i2c" || host_port.protocol == "i3c" {
            ui.horizontal(|ui| {
                ui.label("Hardware Peripheral:");
                let peripherals: &[&str] = if host_port.protocol == "i3c" {
                    &["I3C1", "I3C2"]
                } else {
                    &["I2C1", "I2C2"]
                };
                let mut selected = host_port.peripheral.clone().unwrap_or_else(|| peripherals[1].to_string());
                egui::ComboBox::from_id_salt("boot_peripheral_combo")
                    .selected_text(selected.clone())
                    .show_ui(ui, |ui| {
                        for p in peripherals {
                            if ui.selectable_value(&mut selected, (*p).to_string(), *p).clicked() {
                                host_port.scl_pin = Some(bareconfig_core::bsp::schema::pin::PinSpec::parse(
                                    if p.ends_with('2') { "PB3" } else { "PB6" },
                                ));
                                host_port.sda_pin = Some(bareconfig_core::bsp::schema::pin::PinSpec::parse(
                                    if p.ends_with('2') { "PB4" } else { "PB7" },
                                ));
                            }
                        }
                    });
                host_port.peripheral = Some(selected);
            });

            ui.horizontal(|ui| {
                ui.label("SCL Pin:");
                let mut scl = host_port.scl_pin.as_ref().map(|p| p.to_klipper_string()).unwrap_or_default();
                if ui.text_edit_singleline(&mut scl).changed() {
                    host_port.scl_pin = Some(bareconfig_core::bsp::schema::pin::PinSpec::parse(&scl));
                }
                ui.label("SDA Pin:");
                let mut sda = host_port.sda_pin.as_ref().map(|p| p.to_klipper_string()).unwrap_or_default();
                if ui.text_edit_singleline(&mut sda).changed() {
                    host_port.sda_pin = Some(bareconfig_core::bsp::schema::pin::PinSpec::parse(&sda));
                }
            });

            ui.label(
                "I2C uses a static 7-bit address (0x08..=0x77) patched into the BBADDR01 slot with \
                 flash_bareboot_swd.py --addr; BareBoot hands node_id + BUS_TYPE_I2C to BareFOC via SoftResetMailbox. \
                 I2C1 uses PB6/PB7 AF4, I2C2 uses PB3/PB4 AF8.",
            );
        }

        ui.horizontal(|ui| {
            ui.label("Boot Window (ms):");
            ui.add(egui::DragValue::new(&mut state.config.bootloader.boot_window_ms).range(50..=10000));
        });

        if let Some(ref mut baud) = host_port.bitrate {
            ui.horizontal(|ui| {
                ui.label("Bitrate / Baud:");
                ui.add(egui::DragValue::new(baud).range(9600..=12_500_000));
            });
        }

        if let Some(ref mut addr) = host_port.address {
            ui.horizontal(|ui| {
                ui.label("Bus Target Address:");
                ui.add(egui::DragValue::new(addr).hexadecimal(2, false, true));
            });
        }
    });

    ui.add_space(10.0);

    ui.horizontal(|ui| {
        if ui.button(RichText::new("Save bareboot.cfg").strong()).clicked() {
            if let Ok(serialized) = serialize_bareboot_cfg(&state.config) {
                if std::fs::write(&state.config_path, serialized).is_ok() {
                    state.status_message = format!("Saved {}", state.config_path);
                } else {
                    state.status_message = format!("Failed to write {}", state.config_path);
                }
            }
        }

        if ui.button(RichText::new("Deploy Custom Target via Makeflash").color(Color32::WHITE).strong()).clicked() {
            worker.send(WorkerCommand::MakeFlash {
                manifest_path: "Cargo.toml".to_string(),
                target_bin: None,
                preserve_nvm: state.config.bootloader.preserve_nvm,
                chip_name: state.config.board.family.clone(),
            });
        }
    });

    ui.add_space(6.0);
    ui.label(RichText::new(&state.status_message).color(Color32::from_rgb(0, 180, 255)));
}
