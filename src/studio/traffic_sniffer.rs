//! Multi-Protocol Bus Traffic Sniffer decoding Katapult, MultiBus, DXL2, and Commander.

use egui::{Color32, RichText, Ui};
use std::collections::VecDeque;
use crate::engine::worker::{PacketDirection, SnifferPacket, SnifferProtocol};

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
) {
    ui.heading("Multi-Protocol Bus Traffic Sniffer");

    // Filter controls
    ui.horizontal(|ui| {
        ui.checkbox(&mut state.filter_katapult, "Katapult");
        ui.checkbox(&mut state.filter_multibus, "MultiBus");
        ui.checkbox(&mut state.filter_dxl2, "Dynamixel DXL2");
        ui.checkbox(&mut state.filter_commander, "Commander");

        ui.add_space(10.0);
        let pause_label = if state.paused { "Resume Sniffer" } else { "Pause" };
        if ui.button(pause_label).clicked() {
            state.paused = !state.paused;
        }

        if ui.button("Clear Log").clicked() {
            state.packets.clear();
        }
    });

    ui.add_space(6.0);

    // Sniffer packets table
    egui::Frame::new()
        .fill(Color32::from_rgb(16, 18, 22))
        .inner_margin(6.0)
        .show(ui, |ui| {
            egui::ScrollArea::vertical().max_height(280.0).stick_to_bottom(true).show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(RichText::new("Time").strong().color(Color32::from_rgb(140, 150, 170)));
                    ui.label(RichText::new("Dir").strong().color(Color32::from_rgb(140, 150, 170)));
                    ui.label(RichText::new("Protocol").strong().color(Color32::from_rgb(140, 150, 170)));
                    ui.label(RichText::new("Decoded Summary & Payload").strong().color(Color32::from_rgb(140, 150, 170)));
                });
                ui.separator();

                for pkt in &state.packets {
                    // Apply filters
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

                    ui.horizontal(|ui| {
                        // Timestamp
                        ui.label(RichText::new(format!("+{:06.3}s", pkt.timestamp_s)).monospace().size(11.0).color(Color32::from_rgb(120, 130, 145)));

                        // Direction
                        let (dir_str, dir_col) = match pkt.direction {
                            PacketDirection::HostToNode => ("TX ->", Color32::from_rgb(0, 180, 255)),
                            PacketDirection::NodeToHost => ("<- RX", Color32::from_rgb(40, 200, 120)),
                        };
                        ui.label(RichText::new(dir_str).monospace().size(11.0).color(dir_col).strong());

                        // Protocol badge
                        let (proto_str, proto_col) = match pkt.protocol {
                            SnifferProtocol::Katapult => ("Katapult", Color32::from_rgb(255, 120, 50)),
                            SnifferProtocol::MultiBus => ("MultiBus", Color32::from_rgb(0, 200, 255)),
                            SnifferProtocol::Dxl2 => ("DXL2", Color32::from_rgb(255, 200, 50)),
                            SnifferProtocol::Commander => ("Commander", Color32::from_rgb(200, 100, 255)),
                            SnifferProtocol::Unknown => ("Raw", Color32::from_rgb(140, 140, 140)),
                        };
                        ui.label(RichText::new(proto_str).monospace().size(11.0).color(proto_col).strong());

                        // Summary
                        ui.label(RichText::new(&pkt.summary).monospace().size(11.0).color(Color32::from_rgb(220, 225, 235)));

                        // Hex bytes
                        let mut hex_str = String::new();
                        for (i, b) in pkt.raw_bytes.iter().enumerate() {
                            if i > 8 {
                                hex_str.push_str("...");
                                break;
                            }
                            hex_str.push_str(&format!("{b:02X} "));
                        }
                        ui.label(RichText::new(format!("[{hex_str}]")).monospace().size(10.0).color(Color32::from_rgb(100, 110, 125)));
                    });
                }
            });
        });
}
