//! Multi-Axis Bus Cockpit for managing multiple actuator nodes.

use egui::{RichText, Ui};
use bareconfig_core::engine::worker::{DiscoveredNode, WorkerCommand, WorkerHandles};
use crate::theme::ThemeMode;

#[derive(Debug, Clone)]
pub struct CockpitNode {
    pub node_id: u8,
    pub model_number: u16,
    pub is_armed: bool,
    pub mode_name: &'static str,
    pub present_pos: f32,
    pub target_pos: f32,
    pub bus_voltage: f32,
    pub temp_c: f32,
}

pub struct CockpitState {
    pub nodes: Vec<CockpitNode>,
}

impl Default for CockpitState {
    fn default() -> Self {
        Self {
            nodes: vec![
                CockpitNode {
                    node_id: 1,
                    model_number: 0x0100,
                    is_armed: true,
                    mode_name: "Position FOC",
                    present_pos: 0.0,
                    target_pos: 0.0,
                    bus_voltage: 12.35,
                    temp_c: 36.5,
                },
            ],
        }
    }
}

impl CockpitState {
    pub fn update_from_discovery(&mut self, node: &DiscoveredNode) {
        if !self.nodes.iter().any(|n| n.node_id == node.node_id) {
            self.nodes.push(CockpitNode {
                node_id: node.node_id,
                model_number: node.model_number,
                is_armed: false,
                mode_name: "Position FOC",
                present_pos: 0.0,
                target_pos: 0.0,
                bus_voltage: 12.0,
                temp_c: 35.0,
            });
        }
    }

    pub fn update_telemetry(&mut self, node_id: u8, pos: f32, bus_v: f32, temp: f32) {
        if let Some(n) = self.nodes.iter_mut().find(|n| n.node_id == node_id) {
            n.present_pos = pos;
            n.bus_voltage = bus_v;
            n.temp_c = temp;
        }
    }
}

pub fn render_cockpit(
    state: &mut CockpitState,
    ui: &mut Ui,
    worker: &WorkerHandles,
    theme: &ThemeMode,
) {
    ui.heading("Multi-Axis Bus Cockpit");
    ui.label("Status and multi-node synchronization over the shared bus.");
    ui.add_space(6.0);

    // Global bus buttons
    ui.horizontal_wrapped(|ui| {
        if ui.add_sized([96.0, 34.0], egui::Button::new(RichText::new("Scan Bus").strong())).clicked() {
            worker.send(WorkerCommand::ScanNodes);
        }

        if ui.add_sized([175.0, 34.0], egui::Button::new(RichText::new("EMERGENCY STOP (ALL)").color(theme.error()).strong())).clicked() {
            for node in &mut state.nodes {
                node.is_armed = false;
                worker.send(WorkerCommand::SetTorqueEnable { node_id: node.node_id, enable: false });
                worker.send(WorkerCommand::SetGoalVelocity { node_id: node.node_id, velocity: 0.0 });
            }
        }

        if ui.add_sized([130.0, 34.0], egui::Button::new(RichText::new("Sync Target 0.0").strong())).clicked() {
            for node in &mut state.nodes {
                node.target_pos = 0.0;
                worker.send(WorkerCommand::SetGoalPosition { node_id: node.node_id, position: 0.0 });
            }
        }
    });

    ui.add_space(8.0);

    // Node Cards Table
    for node in &mut state.nodes {
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new(format!("Node #{}", node.node_id)).strong().size(15.0));
                ui.label(format!("Model 0x{:04X}", node.model_number));
                ui.label(format!("Mode: {}", node.mode_name));
                ui.label(format!("{:.1} V", node.bus_voltage));
                ui.label(format!("{:.1} C", node.temp_c));

                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let arm_btn_text = if node.is_armed { "DISARM" } else { "ARM" };
                    let arm_color = if node.is_armed {
                        theme.error()
                    } else {
                        theme.success()
                    };
                    if ui.add_sized([84.0, 34.0], egui::Button::new(RichText::new(arm_btn_text).color(arm_color).strong())).clicked() {
                        node.is_armed = !node.is_armed;
                        worker.send(WorkerCommand::SetTorqueEnable {
                            node_id: node.node_id,
                            enable: node.is_armed,
                        });
                    }
                });
            });

            ui.add_space(4.0);
            ui.horizontal(|ui| {
                ui.label(format!("Actual: {:.3} rad", node.present_pos));
                ui.label("Target:");
                let drag = ui.add(egui::DragValue::new(&mut node.target_pos).speed(0.02).suffix(" rad"));
                if drag.changed() {
                    worker.send(WorkerCommand::SetGoalPosition {
                        node_id: node.node_id,
                        position: node.target_pos,
                    });
                }
            });
        });
        ui.add_space(6.0);
    }
}
