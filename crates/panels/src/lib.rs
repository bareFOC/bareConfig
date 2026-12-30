//! Pure, zero-OS-dependency `egui 0.37` commissioning panels shared verbatim
//! between standalone `bareConfig` and `RockyControl`'s `Hardware` tab.
//!
//! Covers only the 4 essential robot bring-up panels:
//! 1. [`render_boards_sensors_panel`] — scanned nodes, board/joint names, `REG_SENSOR_MAP`, `S0..S3 |B| (mT)`
//! 2. [`render_joints_zero_panel`] — joint slot names, sensor map, `Save to NVM`, `Reboot Node`
//! 3. [`render_health_power_panel`] — bridge `BUS_LOCAL` health, reset reason, crash dump, download mode
//! 4. [`render_firmware_ota_panel`] — Torque-OFF guarded BareBoot OTA panel
//!
//! Advanced FOC bench tools (oscilloscope, vector scope, hex inspector, traffic
//! sniffer, BSP pin editor, SWD bootloader flasher) stay exclusively in `bareConfig`.

use egui::{Color32, RichText};

/// Reading from one 3D Hall magnetometer slot (`S0..S3`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MagSlotView {
    pub norm_mt: f32,
    pub active: bool,
}

/// Scanned BareFOC actuator node row for the shared **Boards & Sensors** table.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BoardSensorView {
    pub addr: u8,
    pub board_name: String,
    pub joint_names: [String; 4],
    pub sensor_map: Option<[u8; 4]>,
    pub mag_slots: [MagSlotView; 4],
    pub active_sensor_count: u8,
    pub status_note: String,
}

/// Bridge MCU `BUS_LOCAL` health snapshot.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BridgeHealthView {
    pub fw_version: u32,
    pub reset_reason: u32,
    pub boot_failures: u32,
    pub control_ticks: u32,
    pub max_step_us: u32,
    pub crash_len: u32,
}

/// User actions emitted by the shared panels (handled by each host app's worker).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum PanelAction {
    SelectNode(u8),
    SelectJointSlot(u8),
    WriteJointName { addr: u8, slot: u8, name: String },
    WriteSensorMap { addr: u8, map: [u8; 4] },
    SaveConfigNvm { addr: u8 },
    RebootNode { addr: u8 },
    RefreshBridgeHealth,
    RebootBridgeDownload,
}

/// Theme colors passed by the host app so panels inherit light/dark palettes cleanly.
#[derive(Clone, Copy, Debug)]
pub struct PanelPalette {
    pub ink_primary: Color32,
    pub ink_secondary: Color32,
    pub ink_muted: Color32,
    pub ok_green: Color32,
}

impl Default for PanelPalette {
    fn default() -> Self {
        Self {
            ink_primary: Color32::from_rgb(230, 236, 245),
            ink_secondary: Color32::from_rgb(165, 178, 196),
            ink_muted: Color32::from_rgb(115, 128, 148),
            ok_green: Color32::from_rgb(24, 134, 75),
        }
    }
}

/// Mutable view state passed into the 4 shared panel functions.
pub struct PanelState<'a> {
    pub boards: &'a [BoardSensorView],
    pub selected_node: Option<u8>,
    pub busy: bool,
    pub edit_joint_slot: &'a mut u8,
    pub edit_joint_name: &'a mut String,
    pub edit_sensor_map: &'a mut [u8; 4],
    pub bridge_health: Option<&'a BridgeHealthView>,
    pub firmware_path: &'a mut String,
    pub palette: PanelPalette,
}

/// Panel 1: **Boards & Sensors** table.
pub fn render_boards_sensors_panel(ui: &mut egui::Ui, st: &mut PanelState<'_>) -> Option<PanelAction> {
    let mut action = None;
    ui.heading("Connected Boards & Sensors");
    ui.add_space(6.0);

    if st.boards.is_empty() {
        ui.label(
            RichText::new("No boards scanned yet. Click Scan Bus to inspect connected nodes.")
                .color(st.palette.ink_muted),
        );
        return None;
    }

    egui::Grid::new("shared_hw_boards_sensor_grid")
        .striped(true)
        .spacing([14.0, 8.0])
        .show(ui, |ui| {
            for h in [
                "Addr",
                "Board",
                "Joints",
                "Sensor Map",
                "S0..S3 |B| (mT)",
                "Active",
                "Status",
            ] {
                ui.label(RichText::new(h).strong().color(st.palette.ink_primary));
            }
            ui.end_row();

            for row in st.boards {
                let sel = st.selected_node == Some(row.addr);
                if ui
                    .selectable_label(sel, format!("0x{:02X}", row.addr))
                    .clicked()
                {
                    action = Some(PanelAction::SelectNode(row.addr));
                }
                ui.label(if row.board_name.is_empty() {
                    "—"
                } else {
                    &row.board_name
                });
                let jlist: Vec<&str> = row
                    .joint_names
                    .iter()
                    .filter(|s| !s.is_empty())
                    .map(String::as_str)
                    .collect();
                ui.label(if jlist.is_empty() {
                    "—".to_string()
                } else {
                    jlist.join(", ")
                });
                ui.label(match row.sensor_map {
                    Some(m) => format!("[{},{},{},{}]", m[0], m[1], m[2], m[3]),
                    None => "—".to_string(),
                });
                let mag_txt: Vec<String> = row
                    .mag_slots
                    .iter()
                    .enumerate()
                    .map(|(i, s)| {
                        if s.active {
                            format!("S{i}:{:.1}", s.norm_mt)
                        } else {
                            format!("S{i}:—")
                        }
                    })
                    .collect();
                ui.label(RichText::new(mag_txt.join("  ")).monospace().size(11.5));
                let count_color = if row.active_sensor_count > 0 {
                    st.palette.ok_green
                } else {
                    st.palette.ink_muted
                };
                ui.label(
                    RichText::new(format!("{}", row.active_sensor_count))
                        .strong()
                        .color(count_color),
                );
                ui.label(&row.status_note);
                ui.end_row();
            }
        });

    action
}

/// Panel 2: **Joints, Sensor Map & NVM Save**.
pub fn render_joints_zero_panel(ui: &mut egui::Ui, st: &mut PanelState<'_>) -> Option<PanelAction> {
    let mut action = None;
    ui.heading("Joints, Sensor Map & NVM Save");
    ui.add_space(6.0);

    let Some(addr) = st.selected_node else {
        ui.label(
            RichText::new("Scan the bus and select a board row first.").color(st.palette.ink_muted),
        );
        return None;
    };
    ui.label(RichText::new(format!("Selected Node: 0x{addr:02X}")).strong());
    ui.add_space(8.0);

    ui.horizontal(|ui| {
        ui.label("Joint slot:");
        for s in 0u8..4 {
            if ui
                .selectable_label(*st.edit_joint_slot == s, format!("J{s}"))
                .clicked()
            {
                *st.edit_joint_slot = s;
                action = Some(PanelAction::SelectJointSlot(s));
            }
        }
    });
    ui.horizontal(|ui| {
        ui.label("Name (max 11 chars):");
        ui.add(egui::TextEdit::singleline(st.edit_joint_name).desired_width(180.0));
        if ui
            .add_enabled(!st.busy, egui::Button::new("Write Name"))
            .clicked()
        {
            action = Some(PanelAction::WriteJointName {
                addr,
                slot: *st.edit_joint_slot,
                name: st.edit_joint_name.clone(),
            });
        }
    });

    ui.add_space(10.0);
    ui.horizontal(|ui| {
        ui.label("REG_SENSOR_MAP [M0..M3 -> slot]:");
        for i in 0..4 {
            ui.add(egui::DragValue::new(&mut st.edit_sensor_map[i]).range(0..=3));
        }
        if ui
            .add_enabled(!st.busy, egui::Button::new("Write Map"))
            .clicked()
        {
            action = Some(PanelAction::WriteSensorMap {
                addr,
                map: *st.edit_sensor_map,
            });
        }
    });

    ui.add_space(14.0);
    ui.horizontal(|ui| {
        if ui
            .add_enabled(!st.busy, egui::Button::new("Save to NVM"))
            .clicked()
        {
            action = Some(PanelAction::SaveConfigNvm { addr });
        }
        if ui
            .add_enabled(!st.busy, egui::Button::new("Reboot Node"))
            .clicked()
        {
            action = Some(PanelAction::RebootNode { addr });
        }
    });

    action
}

/// Panel 3: **Bridge & Power Health**.
pub fn render_health_power_panel(ui: &mut egui::Ui, st: &mut PanelState<'_>) -> Option<PanelAction> {
    let mut action = None;
    ui.heading("Bridge & Power Health");
    ui.add_space(6.0);

    ui.horizontal(|ui| {
        if ui
            .add_enabled(!st.busy, egui::Button::new("Refresh Health"))
            .clicked()
        {
            action = Some(PanelAction::RefreshBridgeHealth);
        }
        if ui
            .add_enabled(!st.busy, egui::Button::new("Bridge to Download"))
            .clicked()
        {
            action = Some(PanelAction::RebootBridgeDownload);
        }
    });
    ui.add_space(10.0);

    if let Some(snap) = st.bridge_health {
        egui::Grid::new("shared_hw_bridge_health_grid")
            .striped(true)
            .spacing([18.0, 6.0])
            .show(ui, |ui| {
                ui.label("Firmware Version");
                ui.label(format!("0x{:08X}", snap.fw_version));
                ui.end_row();
                ui.label("Last Reset Reason");
                ui.label(format!("{}", snap.reset_reason));
                ui.end_row();
                ui.label("Consecutive Boot Failures");
                ui.label(format!("{}", snap.boot_failures));
                ui.end_row();
                ui.label("Control Ticks");
                ui.label(format!("{}", snap.control_ticks));
                ui.end_row();
                ui.label("Max Control Step");
                ui.label(format!("{} µs", snap.max_step_us));
                ui.end_row();
                ui.label("Crash Dump Length");
                ui.label(format!("{} B", snap.crash_len));
                ui.end_row();
            });
    } else {
        ui.label(
            RichText::new("Click Refresh Health to read BUS_LOCAL diagnostics from the bridge MCU.")
                .color(st.palette.ink_muted),
        );
    }

    action
}

/// Panel 4: **Firmware Update (BareBoot OTA)**.
pub fn render_firmware_ota_panel(ui: &mut egui::Ui, st: &mut PanelState<'_>) -> Option<PanelAction> {
    ui.heading("Firmware Update (BareBoot OTA)");
    ui.add_space(6.0);
    ui.label(
        RichText::new(
            "Torque must be OFF (Teach mode) before flashing. BareBoot OTA runs over the active passthrough link.",
        )
        .color(st.palette.ink_secondary),
    );
    ui.add_space(10.0);
    ui.horizontal(|ui| {
        ui.label("Firmware .bin:");
        ui.add(
            egui::TextEdit::singleline(st.firmware_path)
                .desired_width(320.0)
                .hint_text("/path/to/fishyservo-app.bin"),
        );
    });
    ui.add_space(6.0);
    ui.label(
        RichText::new(
            "Note: Use standalone bareConfig for first-time SWD bootloader flashing and oscilloscope/hex diagnostics.",
        )
        .size(11.5)
        .color(st.palette.ink_muted),
    );
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_palette_and_views_construct() {
        let mut slot = 0u8;
        let mut name = String::new();
        let mut map = [0u8; 4];
        let mut fw = String::new();
        let st = PanelState {
            boards: &[],
            selected_node: None,
            busy: false,
            edit_joint_slot: &mut slot,
            edit_joint_name: &mut name,
            edit_sensor_map: &mut map,
            bridge_health: None,
            firmware_path: &mut fw,
            palette: PanelPalette::default(),
        };
        assert_eq!(st.boards.len(), 0);
        assert!(st.bridge_health.is_none());
    }
}
