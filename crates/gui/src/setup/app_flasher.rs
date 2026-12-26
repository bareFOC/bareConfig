//! BareFOC Application Firmware Flasher View.
//!
//! Compiles and deploys BareFOC motor control application firmware to Sector 1+
//! with Sector 15 NVM calibration preservation and live build logs streaming.

use std::sync::{Arc, Mutex};

use egui::{CornerRadius, Frame, Margin, RichText, Stroke, Ui, Vec2};
use bareconfig_core::bsp::discovery::DiscoveredBoard;
use bareconfig_core::bsp::schema::BarefocBoardConfig;
use bareconfig_core::engine::worker::{WorkerCommand, WorkerHandles};
use crate::icons;
use crate::theme::ThemeMode;

/// One scanned UART Multibus node as shown in the flasher panel.
#[derive(Debug, Clone, Copy)]
pub struct ScannedMultibusNode {
    pub node_uid: u64,
    /// Discovery `state` byte: 0 = bootloader, 1 = app.
    pub state: u8,
    pub addr: Option<u8>,
}

type ScanResult = Result<Vec<ScannedMultibusNode>, String>;
type AssignResult = Result<(u64, u8), String>;
type FlashResult = Result<String, String>;

#[derive(Debug, Clone)]
pub struct AppFlasherState {
    pub selected_board_name: String,
    pub chip_name: String,
    pub preserve_nvm: bool,
    pub flash_in_progress: bool,
    pub logs: Vec<String>,
    // --- UART Multibus segment flashing (task 4.2) ---
    pub serial_device: String,
    pub firmware_path: String,
    /// Session address used by the per-node Assign action.
    pub multibus_addr: u8,
    pub scanned_nodes: Vec<ScannedMultibusNode>,
    /// Per-row joint-name text inputs, parallel to `scanned_nodes`.
    pub joint_inputs: Vec<String>,
    /// UID -> joint bindings recorded in this panel session.
    pub joint_bindings: Vec<(u64, String)>,
    pub multibus_busy: bool,
    scan_result: Arc<Mutex<Option<ScanResult>>>,
    assign_result: Arc<Mutex<Option<AssignResult>>>,
    flash_result: Arc<Mutex<Option<FlashResult>>>,
}

impl Default for AppFlasherState {
    fn default() -> Self {
        Self {
            selected_board_name: "miniata-stm32h5".to_string(),
            chip_name: "STM32H503KBUx".to_string(),
            preserve_nvm: true, // Safe default per OTA specification
            flash_in_progress: false,
            logs: vec![
                "[build] BareFOC application compiler pipeline ready".to_string(),
                "[build] Target app partition: 0x08006000+ (after 16 KB BareBoot + 8 KB journal)".to_string(),
            ],
            serial_device: "/dev/ttyUSB0".to_string(),
            firmware_path: "firmware.bin".to_string(),
            multibus_addr: 0x30,
            scanned_nodes: Vec::new(),
            joint_inputs: Vec::new(),
            joint_bindings: Vec::new(),
            multibus_busy: false,
            scan_result: Arc::new(Mutex::new(None)),
            assign_result: Arc::new(Mutex::new(None)),
            flash_result: Arc::new(Mutex::new(None)),
        }
    }
}

pub fn render_app_flasher(
    state: &mut AppFlasherState,
    ui: &mut Ui,
    available_boards: &[BarefocBoardConfig],
    discovered_boards: &[DiscoveredBoard],
    worker: &WorkerHandles,
    theme: &ThemeMode,
) {
    let bg_card = theme.bg_surface();
    let border_color = theme.border();
    let text_main = theme.text_primary();
    let text_muted = theme.text_muted();
    let accent_cyan = theme.accent_barefoc();
    let success_color = theme.success();
    let warning_color = theme.warning();

    ui.vertical(|ui| {
        ui.horizontal(|ui| {
            icons::render_icon(ui, "cpu", 20.0, accent_cyan);
            ui.add_space(6.0);
            ui.heading(
                RichText::new("BareFOC Application Flasher (Sector 1+)")
                    .size(18.0)
                    .strong()
                    .color(text_main),
            );
        });
        ui.label(
            RichText::new("Compile and deploy BareFOC motor application firmware to Sector 1+.")
                .size(12.0)
                .color(text_muted),
        );
        ui.add_space(10.0);

        // Parameters Card
        Frame::new()
            .fill(bg_card)
            .stroke(Stroke::new(1.0, border_color))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(14))
            .show(ui, |ui| {
                ui.label(RichText::new("Application Target Configuration").strong().color(text_main));
                ui.add_space(6.0);

                egui::Grid::new("app_flash_grid")
                    .num_columns(2)
                    .spacing(Vec2::new(16.0, 8.0))
                    .show(ui, |ui| {
                        ui.label(RichText::new("Board BSP:").color(text_muted));
                        egui::ComboBox::from_id_salt("app_board_cb")
                            .selected_text(&state.selected_board_name)
                            .show_ui(ui, |ui| {
                                for b in available_boards {
                                    ui.selectable_value(
                                        &mut state.selected_board_name,
                                        b.board.name.clone(),
                                        b.board.name.clone(),
                                    );
                                }
                            });
                        ui.end_row();

                        ui.label(RichText::new("Target Chip:").color(text_muted));
                        ui.text_edit_singleline(&mut state.chip_name);
                        ui.end_row();
                    });

                // --- UART Multibus segment (scan / identify / bind / flash) ---
                // Poll background-thread results (scan/assign/flash run off
                // the UI thread; slots are Arc<Mutex> so Default+Clone hold).
                if let Ok(mut slot) = state.scan_result.lock() {
                    if let Some(res) = slot.take() {
                        state.multibus_busy = false;
                        match res {
                            Ok(nodes) => {
                                state.joint_inputs = vec![String::new(); nodes.len()];
                                state.logs.push(format!(
                                    "[multibus] scan complete: {} node(s)",
                                    nodes.len()
                                ));
                                state.scanned_nodes = nodes;
                            }
                            Err(e) => state.logs.push(format!("[multibus] scan failed: {e}")),
                        }
                    }
                }
                if let Ok(mut slot) = state.assign_result.lock() {
                    if let Some(res) = slot.take() {
                        state.multibus_busy = false;
                        match res {
                            Ok((uid, addr)) => {
                                for n in &mut state.scanned_nodes {
                                    if n.node_uid == uid {
                                        n.addr = Some(addr);
                                    }
                                }
                                state.logs.push(format!(
                                    "[multibus] assigned UID 0x{uid:016X} -> 0x{addr:02X} (verified by ping)"
                                ));
                            }
                            Err(e) => state.logs.push(format!("[multibus] assign failed: {e}")),
                        }
                    }
                }
                if let Ok(mut slot) = state.flash_result.lock() {
                    if let Some(res) = slot.take() {
                        state.multibus_busy = false;
                        match res {
                            Ok(msg) => state.logs.push(format!("[multibus] {msg}")),
                            Err(e) => state.logs.push(format!("[multibus] flash failed: {e}")),
                        }
                    }
                }

                ui.add_space(10.0);
                ui.separator();
                ui.add_space(10.0);

                Frame::new()
                    .fill(bg_card)
                    .stroke(Stroke::new(1.0, border_color))
                    .corner_radius(CornerRadius::same(8))
                    .inner_margin(Margin::same(14))
                    .show(ui, |ui| {
                        ui.label(
                            RichText::new("UART Multibus Segment (split two-wire)")
                                .strong()
                                .color(text_main),
                        );
                        ui.add_space(4.0);
                        ui.label(
                            RichText::new(
                                "Nodes boot at 115200 (discovery tier) after every reset; the segment raises to \
                                 1 Mbps per session via SET_BAUD and reverts automatically within 2 s without a \
                                 valid envelope. If a node goes silent, rescan at 115200 — no power cycle needed.",
                            )
                            .size(11.0)
                            .color(text_muted),
                        );
                        ui.add_space(6.0);
                        egui::Grid::new("multibus_flash_grid")
                            .num_columns(2)
                            .spacing(Vec2::new(16.0, 8.0))
                            .show(ui, |ui| {
                                ui.label(RichText::new("Serial Device:").color(text_muted));
                                ui.text_edit_singleline(&mut state.serial_device);
                                ui.end_row();
                                ui.label(RichText::new("Firmware Binary:").color(text_muted));
                                ui.text_edit_singleline(&mut state.firmware_path);
                                ui.end_row();
                                ui.label(RichText::new("Assign Address:").color(text_muted));
                                ui.horizontal(|ui| {
                                    let mut a = state.multibus_addr as i32;
                                    if ui
                                        .add(egui::DragValue::new(&mut a).range(0x01..=0x7F).hexadecimal(2, false, true))
                                        .changed()
                                    {
                                        state.multibus_addr = a as u8;
                                    }
                                    ui.label(RichText::new("session addr for Assign").size(11.0).color(text_muted));
                                });
                                ui.end_row();
                            });

                        #[cfg(not(target_arch = "wasm32"))]
                        {
                            ui.add_space(8.0);
                            if ui
                                .add_enabled(
                                    !state.multibus_busy,
                                    egui::Button::new(
                                        RichText::new("Scan Segment (115200)").size(12.0).color(text_main),
                                    )
                                    .fill(bg_card)
                                    .stroke(Stroke::new(1.0, border_color))
                                    .corner_radius(CornerRadius::same(6)),
                                )
                                .clicked()
                            {
                                state.multibus_busy = true;
                                let device = state.serial_device.clone();
                                let slot = state.scan_result.clone();
                                std::thread::spawn(move || {
                                    let res = (|| -> ScanResult {
                                        let serial = bareboot_client::SerialBus::new(&device, 115_200)
                                            .map_err(|e| e.to_string())?;
                                        let mut bus = bareboot_client::SerialMultibusBus::new(
                                            serial, 0, 115_200,
                                        );
                                        let nodes = bus.scan_segment().map_err(|e| e.to_string())?;
                                        Ok(nodes
                                            .iter()
                                            .map(|n| ScannedMultibusNode {
                                                node_uid: n.node_uid,
                                                state: n.state,
                                                addr: n.addr,
                                            })
                                            .collect())
                                    })();
                                    if let Ok(mut s) = slot.lock() {
                                        *s = Some(res);
                                    }
                                });
                            }
                        }
                        #[cfg(target_arch = "wasm32")]
                        ui.label(
                            RichText::new("UART Multibus scan/flash runs on desktop (Linux) builds.")
                                .size(11.0)
                                .color(text_muted),
                        );

                        // Scanned node list with identify/bind + per-node actions.
                        for i in 0..state.scanned_nodes.len() {
                            let node = state.scanned_nodes[i];
                            let state_label = if node.state == 0 { "bootloader" } else { "app" };
                            let addr_label = node
                                .addr
                                .map(|a| format!("0x{a:02X}"))
                                .unwrap_or_else(|| "unassigned".to_string());
                            ui.add_space(6.0);
                            ui.horizontal(|ui| {
                                ui.label(
                                    RichText::new(format!(
                                        "UID 0x{:016X}  {state_label}  addr {addr_label}",
                                        node.node_uid
                                    ))
                                    .monospace()
                                    .size(11.0)
                                    .color(text_main),
                                );
                            });
                            #[cfg(not(target_arch = "wasm32"))]
                            ui.horizontal(|ui| {
                                if i < state.joint_inputs.len() {
                                    ui.text_edit_singleline(&mut state.joint_inputs[i]);
                                }
                                if ui.button("Bind Joint").clicked() {
                                    let joint = state
                                        .joint_inputs
                                        .get(i)
                                        .cloned()
                                        .unwrap_or_default();
                                    if !joint.trim().is_empty() {
                                        state
                                            .joint_bindings
                                            .retain(|(uid, _)| *uid != node.node_uid);
                                        state.joint_bindings.push((node.node_uid, joint.clone()));
                                        state.logs.push(format!(
                                            "[multibus] bound UID 0x{:016X} -> {joint}",
                                            node.node_uid
                                        ));
                                    }
                                }
                                if ui
                                    .add_enabled(!state.multibus_busy, egui::Button::new("Assign"))
                                    .clicked()
                                {
                                    state.multibus_busy = true;
                                    let device = state.serial_device.clone();
                                    let target = state.multibus_addr;
                                    let uid = node.node_uid;
                                    let slot = state.assign_result.clone();
                                    std::thread::spawn(move || {
                                        let res = (|| -> AssignResult {
                                            let serial =
                                                bareboot_client::SerialBus::new(&device, 115_200)
                                                    .map_err(|e| e.to_string())?;
                                            let mut bus =
                                                bareboot_client::SerialMultibusBus::new(
                                                    serial, 0, 115_200,
                                                );
                                            bus.assign_addr(uid, target, false)
                                                .map(|_| (uid, target))
                                                .map_err(|e| e.to_string())
                                        })();
                                        if let Ok(mut s) = slot.lock() {
                                            *s = Some(res);
                                        }
                                    });
                                }
                                let can_flash = node.addr.is_some() && !state.multibus_busy;
                                if ui
                                    .add_enabled(can_flash, egui::Button::new("Flash Node"))
                                    .clicked()
                                {
                                    state.multibus_busy = true;
                                    let device = state.serial_device.clone();
                                    let path = state.firmware_path.clone();
                                    let addr = node.addr.unwrap();
                                    let slot = state.flash_result.clone();
                                    std::thread::spawn(move || {
                                        let res = (|| -> FlashResult {
                                            let bytes = std::fs::read(&path)
                                                .map_err(|e| format!("read {path}: {e}"))?;
                                            let serial =
                                                bareboot_client::SerialBus::new(&device, 115_200)
                                                    .map_err(|e| e.to_string())?;
                                            let bus = bareboot_client::SerialMultibusBus::new(
                                                serial, addr, 115_200,
                                            );
                                            bareboot_client::run_flash(
                                                Box::new(bus),
                                                &bytes,
                                                5,
                                                true,
                                                |_| {},
                                                |_| {},
                                            )
                                            .map_err(|e| e.to_string())?;
                                            Ok(format!(
                                                "flashed {} bytes to node 0x{addr:02X} via {path}",
                                                bytes.len()
                                            ))
                                        })();
                                        if let Ok(mut s) = slot.lock() {
                                            *s = Some(res);
                                        }
                                    });
                                }
                            });
                        }
                        if !state.joint_bindings.is_empty() {
                            ui.add_space(6.0);
                            let binds: Vec<String> = state
                                .joint_bindings
                                .iter()
                                .map(|(uid, j)| format!("0x{uid:016X} -> {j}"))
                                .collect();
                            ui.label(
                                RichText::new(format!("Joint bindings: {}", binds.join(", ")))
                                    .size(11.0)
                                    .color(text_muted),
                            );
                        }
                    });

                ui.add_space(10.0);
                ui.separator();
                ui.add_space(10.0);

                // NVM preservation toggle
                ui.checkbox(
                    &mut state.preserve_nvm,
                    RichText::new("Preserve Motor Calibration (Sector 15 NVM)").strong().color(text_main),
                );

                let hint = if state.preserve_nvm {
                    "SAFE: Application updates only code sectors. Zero electrical angle, direction, and PID gains remain untouched."
                } else {
                    "WARNING: Sector 15 will be overwritten with defaults declared in barefoc.cfg."
                };
                let hint_col = if state.preserve_nvm { success_color } else { warning_color };
                ui.label(RichText::new(hint).size(11.0).color(hint_col));

                ui.add_space(12.0);

                // Action buttons
                ui.horizontal(|ui| {
                    let btn_text = if state.flash_in_progress {
                        "Compiling & Flashing..."
                    } else {
                        "Run Makeflash Pipeline"
                    };

                    let flash_btn = egui::Button::new(
                        RichText::new(btn_text).size(13.0).strong().color(theme.primary_content()),
                    )
                    .fill(theme.primary())
                    .stroke(Stroke::new(1.0, border_color))
                    .corner_radius(CornerRadius::same(6));

                    if ui.add(flash_btn).clicked() && !state.flash_in_progress {
                        state.flash_in_progress = true;
                        state.logs.push(format!("[makeflash] Target board: {}", state.selected_board_name));
                        state.logs.push(format!("[makeflash] Chip: {}, preserve_nvm: {}", state.chip_name, state.preserve_nvm));

                        worker.send(WorkerCommand::MakeFlash {
                            manifest_path: "Cargo.toml".to_string(),
                            target_bin: None,
                            preserve_nvm: state.preserve_nvm,
                            chip_name: state.chip_name.clone(),
                        });
                    }

                    let export_btn = egui::Button::new(
                        RichText::new("Export Settings to TOML").size(12.0).color(text_main),
                    )
                    .fill(bg_card)
                    .stroke(Stroke::new(1.0, border_color))
                    .corner_radius(CornerRadius::same(6));

                    if ui.add(export_btn).clicked() {
                        let matched = discovered_boards
                            .iter()
                            .find(|b| b.config.board.name == state.selected_board_name);
                        let cfg_path = matched
                            .and_then(|b| b.path.as_ref())
                            .map(|p| p.to_string_lossy().to_string())
                            .unwrap_or_else(|| format!("bareFOC/examples/{}/barefoc.cfg", state.selected_board_name));
                        #[cfg(target_arch = "wasm32")]
                        {
                            let content = matched
                                .and_then(|b| b.raw_cfg.as_deref())
                                .unwrap_or(crate::setup::cfg_editor::DEFAULT_MINIATA_SAMPLE);
                            if let Err(err) = bareconfig_core::bsp::discovery::trigger_browser_download("barefoc.cfg", content) {
                                state.logs.push(format!("[export] Download failed: {err}"));
                            } else {
                                state.logs.push("[export] Triggered browser download of barefoc.cfg".to_string());
                            }
                        }
                        #[cfg(not(target_arch = "wasm32"))]
                        {
                            state.logs.push(format!("[export] Exporting live settings to {cfg_path}"));
                            worker.send(WorkerCommand::ExportLiveSettingsToCfg {
                                node_id: 1,
                                bsp_name: state.selected_board_name.clone(),
                                cfg_path,
                            });
                        }
                    }
                });
            });

        ui.add_space(10.0);

        // Build & Flash Log Console
        ui.label(RichText::new("Build & Flash Console:").strong().color(text_main));
        let log_h = (ui.available_height() - 16.0).max(140.0);
        Frame::new()
            .fill(theme.bg_base())
            .stroke(Stroke::new(1.0, border_color))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(8))
            .show(ui, |ui| {
                egui::ScrollArea::vertical()
                    .max_height(log_h)
                    .stick_to_bottom(true)
                    .show(ui, |ui| {
                        for line in &state.logs {
                            ui.label(RichText::new(line).monospace().size(11.0).color(text_muted));
                        }
                    });
            });
    });
}
