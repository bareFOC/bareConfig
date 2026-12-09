//! Multi-Protocol Bus Traffic Sniffer decoding Katapult, MultiBus, DXL2, and Commander.

use egui::{RichText, Ui};
use std::collections::VecDeque;
use bareconfig_core::engine::worker::{PacketDirection, SnifferPacket, SnifferProtocol};
use crate::theme::ThemeMode;
use crate::ui_kit;

const MAX_SNIFFER_PACKETS: usize = 500;

pub struct SnifferState {
    pub packets: VecDeque<SnifferPacket>,
    pub paused: bool,
    pub filter_katapult: bool,
    pub filter_multibus: bool,
    pub filter_dxl2: bool,
    pub filter_commander: bool,
}

impl Default for SnifferState {
    fn default() -> Self {
        Self {
            packets: VecDeque::with_capacity(MAX_SNIFFER_PACKETS),
            paused: false,
            filter_katapult: true,
            filter_multibus: true,
            filter_dxl2: true,
            filter_commander: true,
        }
    }
}

impl SnifferState {
    pub fn push_packet(&mut self, pkt: SnifferPacket) {
        if self.paused {
            return;
        }
        if self.packets.len() >= MAX_SNIFFER_PACKETS {
            self.packets.pop_front();
        }
        self.packets.push_back(pkt);
    }
}

pub fn render_traffic_sniffer(
    state: &mut SnifferState,
    ui: &mut Ui,
    theme: &ThemeMode,
) {
    let content_w = ui.available_width().max(320.0);
    let status = if state.paused {
        Some((
            "Capture paused — incoming bus packets are not recorded.",
            theme.warning(),
        ))
    } else {
        None
    };

    ui_kit::workspace_header(
        ui,
        theme,
        content_w,
        "document-text",
        "Bus Sniffer",
        "Live multi-protocol packet decoder for Katapult, MultiBus, Dynamixel DXL2 & Commander.",
        status,
        |ui| {
            let toggle_clicked = if state.paused {
                ui_kit::primary_button(ui, theme, "Resume Capture", true).clicked()
            } else {
                ui_kit::secondary_button(ui, theme, "Pause", true).clicked()
            };
            if toggle_clicked {
                state.paused = !state.paused;
            }
            if ui_kit::danger_button(ui, theme, "Clear Log", !state.packets.is_empty()).clicked() {
                state.packets.clear();
            }
        },
    );

    ui.add_space(ui_kit::COL_GAP);

    ui_kit::section_card(ui, theme, content_w, |ui, _inner_w| {
        // Protocol filter row
        ui.horizontal_wrapped(|ui| {
            ui.label(
                RichText::new("Protocols:")
                    .size(12.0)
                    .strong()
                    .color(theme.text_muted()),
            );
            ui.checkbox(&mut state.filter_katapult, "Katapult");
            ui.checkbox(&mut state.filter_multibus, "MultiBus");
            ui.checkbox(&mut state.filter_dxl2, "Dynamixel DXL2");
            ui.checkbox(&mut state.filter_commander, "Commander");

            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.label(
                    RichText::new(format!("{} packets", state.packets.len()))
                        .monospace()
                        .size(11.0)
                        .color(theme.text_muted()),
                );
            });
        });

        ui.add_space(8.0);
        ui.separator();
        ui.add_space(8.0);

        let max_h = (ui.available_height() - 8.0).max(200.0);
        egui::ScrollArea::vertical()
            .max_height(max_h)
            .stick_to_bottom(true)
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new("Time")
                            .size(11.5)
                            .strong()
                            .color(theme.text_muted()),
                    );
                    ui.label(
                        RichText::new("Dir")
                            .size(11.5)
                            .strong()
                            .color(theme.text_muted()),
                    );
                    ui.label(
                        RichText::new("Protocol")
                            .size(11.5)
                            .strong()
                            .color(theme.text_muted()),
                    );
                    ui.label(
                        RichText::new("Decoded Summary & Payload")
                            .size(11.5)
                            .strong()
                            .color(theme.text_muted()),
                    );
                });
                ui.separator();

                let mut shown = 0usize;
                for pkt in &state.packets {
                    let allowed = match pkt.protocol {
                        SnifferProtocol::Katapult => state.filter_katapult,
                        SnifferProtocol::MultiBus => state.filter_multibus,
                        SnifferProtocol::Dxl2 => state.filter_dxl2,
                        SnifferProtocol::Commander => state.filter_commander,
                        SnifferProtocol::Unknown => true,
                    };
                    if !allowed {
                        continue;
                    }
                    shown += 1;

                    ui.horizontal_wrapped(|ui| {
                        ui.label(
                            RichText::new(format!("+{:06.3}s", pkt.timestamp_s))
                                .monospace()
                                .size(12.0)
                                .color(theme.text_muted()),
                        );

                        let (dir_str, dir_col) = match pkt.direction {
                            PacketDirection::HostToNode => ("TX ->", theme.info()),
                            PacketDirection::NodeToHost => ("<- RX", theme.success()),
                        };
                        ui.label(
                            RichText::new(dir_str)
                                .monospace()
                                .size(12.0)
                                .color(dir_col)
                                .strong(),
                        );

                        let (proto_str, proto_col) = match pkt.protocol {
                            SnifferProtocol::Katapult => ("Katapult", theme.warning()),
                            SnifferProtocol::MultiBus => ("MultiBus", theme.info()),
                            SnifferProtocol::Dxl2 => ("DXL2", theme.accent()),
                            SnifferProtocol::Commander => ("Commander", theme.secondary()),
                            SnifferProtocol::Unknown => ("Raw", theme.text_muted()),
                        };
                        ui.label(
                            RichText::new(proto_str)
                                .monospace()
                                .size(12.0)
                                .color(proto_col)
                                .strong(),
                        );

                        ui.label(
                            RichText::new(&pkt.summary)
                                .monospace()
                                .size(12.0)
                                .color(theme.base_content()),
                        );

                        let mut hex_str = String::new();
                        for (i, b) in pkt.raw_bytes.iter().enumerate() {
                            if i > 8 {
                                hex_str.push_str("...");
                                break;
                            }
                            hex_str.push_str(&format!("{b:02X} "));
                        }
                        ui.label(
                            RichText::new(format!("[{hex_str}]"))
                                .monospace()
                                .size(11.0)
                                .color(theme.text_muted()),
                        );
                    });
                }

                if shown == 0 {
                    ui.add_space(12.0);
                    ui.label(
                        RichText::new(
                            "No bus packets captured yet. Connect hardware or start Offline Simulation to observe live frames.",
                        )
                        .size(12.0)
                        .color(theme.text_muted()),
                    );
                }
            });
    });
}
