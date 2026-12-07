//! Cascaded Loop Block Diagram with interactive P/I/D pills.

use egui::{RichText, Stroke, Ui};
use crate::engine::registers;
use crate::engine::worker::{WorkerCommand, WorkerHandles};
use crate::theme::ThemeMode;

pub struct CascadedDiagramState {
    /// Outer-loop selector for the active joint: `false` = PID, `true` = ADRC.
    pub outer_adrc: bool,
    /// ADRC controller bandwidth ωc (rad/s) for the active joint.
    pub adrc_omega_c: f32,
    /// ADRC observer bandwidth ωo (rad/s) for the active joint.
    pub adrc_omega_o: f32,
    /// ADRC nominal control gain b0 for the active joint.
    pub adrc_b0: f32,
    /// ADRC symmetric output limit (`0` = unlimited) for the active joint.
    pub adrc_limit: f32,

    pub pos_p: f32,
    pub pos_i: f32,
    pub pos_d: f32,
    pub vel_limit: f32,

    pub vel_p: f32,
    pub vel_i: f32,
    pub vel_d: f32,
    pub vel_ramp: f32,

    pub iq_p: f32,
    pub iq_i: f32,
    pub current_limit: f32,
}

impl Default for CascadedDiagramState {
    fn default() -> Self {
        Self {
            outer_adrc: false,
            adrc_omega_c: registers::DEFAULT_ADRC_OMEGA_C,
            adrc_omega_o: registers::DEFAULT_ADRC_OMEGA_O,
            adrc_b0: registers::DEFAULT_ADRC_B0,
            adrc_limit: registers::DEFAULT_ADRC_LIMIT,

            pos_p: 25.0,
            pos_i: 0.0,
            pos_d: 0.05,
            vel_limit: 150.0,

            vel_p: 0.25,
            vel_i: 3.5,
            vel_d: 0.001,
            vel_ramp: 100.0,

            iq_p: 3.0,
            iq_i: 120.0,
            current_limit: 2.5,
        }
    }
}

pub fn render_cascaded_diagram(
    state: &mut CascadedDiagramState,
    ui: &mut Ui,
    worker: &WorkerHandles,
    theme: &ThemeMode,
    active_joint: usize,
) {
    ui.heading("Cascaded Control Loop Diagram");
    ui.label("Interactive block diagram with live gain pills. Adjusting pills writes to actuator RAM.");
    ui.add_space(6.0);

    // Outer joint-loop selector: PID (default) or 2nd-order LADRC.
    // Writes target the active joint's extended registers
    // (OuterController{i}Mode / Adrc*{i} at 0x264..0x2A8).
    let joint_slot = active_joint.min(3);
    egui::Frame::group(ui.style()).show(ui, |ui| {
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("Outer Joint Loop").strong().color(theme.info()));
            let mode_reg = registers::reg_outer_controller_mode(joint_slot)
                .map(|off| off as u16)
                .unwrap_or(registers::REG_OUTER_CONTROLLER0_MODE);
            if ui
                .checkbox(&mut state.outer_adrc, "ADRC (ESO)")
                .changed()
            {
                let mode = if state.outer_adrc {
                    registers::OUTER_CONTROLLER_ADRC
                } else {
                    registers::OUTER_CONTROLLER_PID
                };
                worker.send(WorkerCommand::WriteRegister {
                    node_id: 1,
                    address: mode_reg,
                    data: vec![mode],
                });
            }
            ui.label(if state.outer_adrc { "LADRC active" } else { "PID active" });
        });
        if state.outer_adrc {
            ui.add_space(4.0);
            ui.label(
                RichText::new("u = (kp·(θref−z1) − kd·z2 − z3)/b0 · kp=ωc², kd=2ωc, β={3ωo, 3ωo², ωo³} · ESO anti-windup via u_sat")
                    .size(11.0)
                    .color(theme.text_muted()),
            );
            ui.add_space(4.0);
            let pill = |ui: &mut Ui,
                        state: &mut CascadedDiagramState,
                        name: &str,
                        get: fn(&mut CascadedDiagramState) -> &mut f32,
                        range: std::ops::RangeInclusive<f32>,
                        reg: Option<usize>,
                        worker: &WorkerHandles,
                        theme: &ThemeMode| {
                render_gain_pill(ui, name, get(state), range, worker, reg.map(|o| o as u16).unwrap_or(0), theme);
            };
            ui.horizontal_wrapped(|ui| {
                pill(ui, state, "ωc (rad/s)", |s| &mut s.adrc_omega_c, 1.0..=100.0, registers::reg_adrc_omega_c(joint_slot), worker, theme);
                pill(ui, state, "ωo (rad/s)", |s| &mut s.adrc_omega_o, 5.0..=250.0, registers::reg_adrc_omega_o(joint_slot), worker, theme);
                pill(ui, state, "b0", |s| &mut s.adrc_b0, 0.05..=20.0, registers::reg_adrc_b0(joint_slot), worker, theme);
                pill(ui, state, "Limit", |s| &mut s.adrc_limit, 0.0..=200.0, registers::reg_adrc_limit(joint_slot), worker, theme);
            });
        }
    });
    ui.add_space(8.0);

    // Loop 1: Position Loop Block
    egui::Frame::group(ui.style()).show(ui, |ui| {
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("Position Loop (Angle PID)").strong().color(theme.info()));
            ui.label("-> Velocity Target");
        });
        ui.add_space(4.0);

        ui.horizontal_wrapped(|ui| {
            render_gain_pill(ui, "Kp", &mut state.pos_p, 0.1..=100.0, worker, registers::REG_POS_P_GAIN, theme);
            render_gain_pill(ui, "Ki", &mut state.pos_i, 0.0..=20.0, worker, registers::REG_POS_I_GAIN, theme);
            render_gain_pill(ui, "Kd", &mut state.pos_d, 0.0..=2.0, worker, registers::REG_POS_D_GAIN, theme);
            render_gain_pill(ui, "Limit (rad/s)", &mut state.vel_limit, 10.0..=500.0, worker, registers::REG_VELOCITY_LIMIT, theme);
        });
    });

    ui.add_space(8.0);

    // Loop 2: Velocity Loop Block
    egui::Frame::group(ui.style()).show(ui, |ui| {
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("Velocity Loop (Speed PID)").strong().color(theme.success()));
            ui.label("-> Torque / Current Target");
        });
        ui.add_space(4.0);

        ui.horizontal_wrapped(|ui| {
            render_gain_pill(ui, "Kp", &mut state.vel_p, 0.01..=5.0, worker, registers::REG_VEL_P_GAIN, theme);
            render_gain_pill(ui, "Ki", &mut state.vel_i, 0.1..=50.0, worker, registers::REG_VEL_I_GAIN, theme);
            render_gain_pill(ui, "Kd", &mut state.vel_d, 0.0..=0.1, worker, registers::REG_VEL_D_GAIN, theme);
            render_gain_pill(ui, "Ramp", &mut state.vel_ramp, 10.0..=1000.0, worker, registers::REG_PROFILE_ACCELERATION, theme);
        });
    });

    ui.add_space(8.0);

    // Loop 3: Current / Torque Loop Block
    egui::Frame::group(ui.style()).show(ui, |ui| {
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("Current / FOC Loop (Iq / Id PI)").strong().color(theme.warning()));
            ui.label("-> SVPWM Voltage Modulation");
        });
        ui.add_space(4.0);

        ui.horizontal_wrapped(|ui| {
            render_gain_pill(ui, "Kp", &mut state.iq_p, 0.1..=20.0, worker, registers::REG_IMPEDANCE_KP, theme);
            render_gain_pill(ui, "Ki", &mut state.iq_i, 1.0..=500.0, worker, registers::REG_IMPEDANCE_KD, theme);
            render_gain_pill(ui, "Max I (A)", &mut state.current_limit, 0.2..=20.0, worker, registers::REG_CURRENT_LIMIT, theme);
        });
    });
}

fn render_gain_pill(
    ui: &mut Ui,
    name: &str,
    val: &mut f32,
    range: std::ops::RangeInclusive<f32>,
    worker: &WorkerHandles,
    reg_addr: u16,
    theme: &ThemeMode,
) {
    egui::Frame::new()
        .fill(theme.base_200())
        .stroke(Stroke::new(1.0, theme.base_300()))
        .corner_radius(6.0)
        .inner_margin(6.0)
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(RichText::new(name).size(12.0).color(theme.text_muted()));
                let response = ui.add(egui::DragValue::new(val).range(range).speed(0.01));
                if response.changed() {
                    worker.send(WorkerCommand::WriteRegister {
                        node_id: 1,
                        address: reg_addr,
                        data: val.to_le_bytes().to_vec(),
                    });
                }
            });
        });
}
