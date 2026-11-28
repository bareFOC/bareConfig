//! Multi-Protocol Bus Traffic Sniffer decoding Katapult, MultiBus, DXL2, and Commander.

use egui::{RichText, Stroke, Ui};
use std::collections::VecDeque;
use crate::engine::worker::{PacketDirection, SnifferPacket, SnifferProtocol};
use crate::theme::ThemeMode;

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
    ui.heading("Multi-Protocol Bus Traffic Sniffer");

    // Filter controls
    ui.horizontal_wrapped(|ui| {
        ui.checkbox(&mut state.filter_katapult, "Katapult");
        ui.checkbox(&mut state.filter_multibus, "MultiBus");
        ui.checkbox(&mut state.filter_dxl2, "Dynamixel DXL2");
        ui.checkbox(&mut state.filter_commander, "Commander");

        ui.add_space(8.0);
        let pause_label = if state.paused { "Resume Sniffer" } else { "Pause" };
        if ui.add_sized([110.0, 34.0], egui::Button::new(pause_label)).clicked() {
            state.paused = !state.paused;
        }

        if ui.add_sized([96.0, 34.0], egui::Button::new("Clear Log")).clicked() {
            state.packets.clear();
        }
    });

    ui.add_space(6.0);

    // Sniffer packets table
    let max_h = (ui.available_height() - 16.0).max(200.0);
    egui::Frame::new()
        .fill(theme.base_200())
        .stroke(Stroke::new(1.0, theme.base_300()))
        .corner_radius(8.0)
        .inner_margin(8.0)
        .show(ui, |ui| {
            egui::ScrollArea::vertical().max_height(max_h).stick_to_bottom(true).show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(RichText::new("Time").strong().color(theme.text_muted()));
                    ui.label(RichText::new("Dir").strong().color(theme.text_muted()));
                    ui.label(RichText::new("Protocol").strong().color(theme.text_muted()));
                    ui.label(RichText::new("Decoded Summary & Payload").strong().color(theme.text_muted()));
                });
                ui.separator();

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

                    ui.horizontal_wrapped(|ui| {
                        ui.label(RichText::new(format!("+{:06.3}s", pkt.timestamp_s)).monospace().size(12.0).color(theme.text_muted()));

                        let (dir_str, dir_col) = match pkt.direction {
                            PacketDirection::HostToNode => ("TX ->", theme.info()),
                            PacketDirection::NodeToHost => ("<- RX", theme.success()),
                        };
                        ui.label(RichText::new(dir_str).monospace().size(12.0).color(dir_col).strong());

                        let (proto_str, proto_col) = match pkt.protocol {
                            SnifferProtocol::Katapult => ("Katapult", theme.warning()),
                            SnifferProtocol::MultiBus => ("MultiBus", theme.info()),
                            SnifferProtocol::Dxl2 => ("DXL2", theme.accent()),
                            SnifferProtocol::Commander => ("Commander", theme.secondary()),
                            SnifferProtocol::Unknown => ("Raw", theme.text_muted()),
                        };
                        ui.label(RichText::new(proto_str).monospace().size(12.0).color(proto_col).strong());

                        ui.label(RichText::new(&pkt.summary).monospace().size(12.0).color(theme.base_content()));

                        let mut hex_str = String::new();
                        for (i, b) in pkt.raw_bytes.iter().enumerate() {
                            if i > 8 {
                                hex_str.push_str("...");
                                break;
                            }
                            hex_str.push_str(&format!("{b:02X} "));
                        }
                        ui.label(RichText::new(format!("[{hex_str}]")).monospace().size(11.0).color(theme.text_muted()));
                    });
                }
            });
        });
}
