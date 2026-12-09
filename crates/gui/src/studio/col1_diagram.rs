//! Cascaded Loop Tuning Panel (Outer PID / LADRC -> Velocity PID -> FOC Current PI).

use egui::{CornerRadius, Margin, RichText, Stroke, Ui};
use bareconfig_core::engine::registers;
use bareconfig_core::engine::worker::{WorkerCommand, WorkerHandles};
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
    node_id: u8,
) {
    let border = theme.base_300();
    let text_main = theme.base_content();
    let text_muted = theme.text_muted();
    let accent = theme.info();
    let joint_slot = active_joint.min(3);

    ui.label(
        RichText::new("Cascaded Control Loops")
            .size(15.0)
            .strong()
            .color(text_main),
    );
    ui.label(
        RichText::new("Changes write immediately to actuator RAM. Motion & current limits live in the panel on the right.")
            .size(12.0)
            .color(text_muted),
    );
    ui.add_space(12.0);

    // =========================================================================
    // STAGE 1: OUTER POSITION LOOP — EXPLICIT [ Position PID | ADRC (ESO) ] TOGGLE
    // =========================================================================
    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new("Outer Loop").size(13.5).strong().color(accent));
        ui.label(RichText::new("-> Velocity Target").size(11.5).color(text_muted));

        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let mode_reg = registers::reg_outer_controller_mode(joint_slot)
                .map(|off| off as u16)
                .unwrap_or(registers::REG_OUTER_CONTROLLER0_MODE);

            for (use_adrc, label) in [(true, "ADRC (ESO)"), (false, "Position PID")] {
                let active = state.outer_adrc == use_adrc;
                let btn = egui::Button::new(
                    RichText::new(label)
                        .size(11.5)
                        .strong()
                        .color(if active { theme.primary_content() } else { text_main }),
                )
                .fill(if active { theme.primary() } else { theme.base_100() })
                .stroke(Stroke::new(1.0, if active { theme.primary() } else { border }))
                .corner_radius(CornerRadius::same(5));
                if ui.add_sized([92.0, 26.0], btn).clicked() && !active {
                    state.outer_adrc = use_adrc;
                    let mode = if use_adrc {
                        registers::OUTER_CONTROLLER_ADRC
                    } else {
                        registers::OUTER_CONTROLLER_PID
                    };
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: mode_reg,
                        data: vec![mode],
                    });
                }
            }
        });
    });
    ui.add_space(8.0);

    if state.outer_adrc {
        ui.horizontal_wrapped(|ui| {
            ui.label(
                RichText::new("2nd-Order LADRC (Extended State Observer)")
                    .size(11.5)
                    .color(text_muted),
            )
            .on_hover_text(
                "Control law: u = (kp·(θref − z1) − kd·z2 − z3) / b0\nkp = ωc², kd = 2·ωc, β = {3ωo, 3ωo², ωo³} · ESO anti-windup via u_sat",
            );
            ui.label(
                RichText::new("· hover for control law")
                    .monospace()
                    .size(10.5)
                    .color(accent),
            )
            .on_hover_text(
                "Control law: u = (kp·(θref − z1) − kd·z2 − z3) / b0\nkp = ωc², kd = 2·ωc, β = {3ωo, 3ωo², ωo³} · ESO anti-windup via u_sat",
            );
        });
        ui.add_space(6.0);

        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing = egui::vec2(10.0, 8.0);
            render_gain_input(
                ui,
                "ωc",
                " rad/s",
                &mut state.adrc_omega_c,
                1.0..=100.0,
                0.2,
                worker,
                node_id,
                registers::reg_adrc_omega_c(joint_slot).map(|o| o as u16).unwrap_or(0),
                theme,
            );
            render_gain_input(
                ui,
                "ωo",
                " rad/s",
                &mut state.adrc_omega_o,
                5.0..=250.0,
                0.5,
                worker,
                node_id,
                registers::reg_adrc_omega_o(joint_slot).map(|o| o as u16).unwrap_or(0),
                theme,
            );
            render_gain_input(
                ui,
                "b0",
                "",
                &mut state.adrc_b0,
                0.05..=20.0,
                0.05,
                worker,
                node_id,
                registers::reg_adrc_b0(joint_slot).map(|o| o as u16).unwrap_or(0),
                theme,
            );
            render_gain_input(
                ui,
                "Limit",
                "",
                &mut state.adrc_limit,
                0.0..=200.0,
                0.5,
                worker,
                node_id,
                registers::reg_adrc_limit(joint_slot).map(|o| o as u16).unwrap_or(0),
                theme,
            );
        });
    } else {
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing = egui::vec2(10.0, 8.0);
            render_gain_input(ui, "Kp", "", &mut state.pos_p, 0.1..=100.0, 0.1, worker, node_id, registers::REG_POS_P_GAIN, theme);
            render_gain_input(ui, "Ki", "", &mut state.pos_i, 0.0..=20.0, 0.05, worker, node_id, registers::REG_POS_I_GAIN, theme);
            render_gain_input(ui, "Kd", "", &mut state.pos_d, 0.0..=2.0, 0.005, worker, node_id, registers::REG_POS_D_GAIN, theme);
        });
    }

    ui.add_space(12.0);
    ui.separator();
    ui.add_space(12.0);

    // =========================================================================
    // STAGE 2: VELOCITY LOOP (SPEED PID)
    // =========================================================================
    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new("Velocity Loop (Speed PID)").size(13.5).strong().color(theme.success()));
        ui.label(RichText::new("-> Torque / Current Target").size(11.5).color(text_muted));
    });
    ui.add_space(8.0);
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing = egui::vec2(10.0, 8.0);
        render_gain_input(ui, "Kp", "", &mut state.vel_p, 0.01..=5.0, 0.01, worker, node_id, registers::REG_VEL_P_GAIN, theme);
        render_gain_input(ui, "Ki", "", &mut state.vel_i, 0.1..=50.0, 0.1, worker, node_id, registers::REG_VEL_I_GAIN, theme);
        render_gain_input(ui, "Kd", "", &mut state.vel_d, 0.0..=0.1, 0.001, worker, node_id, registers::REG_VEL_D_GAIN, theme);
    });

    ui.add_space(12.0);
    ui.separator();
    ui.add_space(12.0);

    // =========================================================================
    // STAGE 3: CURRENT / FOC LOOP (Iq / Id PI)
    // =========================================================================
    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new("Current / FOC Loop (Iq / Id PI)").size(13.5).strong().color(theme.warning()));
        ui.label(RichText::new("-> SVPWM Voltage Modulation").size(11.5).color(text_muted));
    });
    ui.add_space(8.0);
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing = egui::vec2(10.0, 8.0);
        render_gain_input(ui, "Kp", "", &mut state.iq_p, 0.1..=20.0, 0.05, worker, node_id, registers::REG_IMPEDANCE_KP, theme);
        render_gain_input(ui, "Ki", "", &mut state.iq_i, 1.0..=500.0, 1.0, worker, node_id, registers::REG_IMPEDANCE_KD, theme);
    });
}

#[allow(clippy::too_many_arguments)]
fn render_gain_input(
    ui: &mut Ui,
    name: &str,
    suffix: &str,
    val: &mut f32,
    range: std::ops::RangeInclusive<f32>,
    speed: f64,
    worker: &WorkerHandles,
    node_id: u8,
    reg_addr: u16,
    theme: &ThemeMode,
) {
    egui::Frame::new()
        .fill(theme.base_100())
        .stroke(Stroke::new(1.0, theme.base_300()))
        .corner_radius(CornerRadius::same(6))
        .inner_margin(Margin::symmetric(9, 5))
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 6.0;
                ui.label(RichText::new(name).monospace().size(12.0).color(theme.text_muted()));
                let mut dv = egui::DragValue::new(val).range(range).speed(speed);
                if !suffix.is_empty() {
                    dv = dv.suffix(suffix);
                }
                if ui.add(dv).changed() {
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: reg_addr,
                        data: val.to_le_bytes().to_vec(),
                    });
                }
            });
        });
}
