//! FOC Vector Scope (Clarke/Park transforms) and SVPWM 6-Sector Hexagon visualizer.

use egui::{Pos2, RichText, Stroke, Ui, Vec2};
use bareconfig_core::engine::worker::TelemetryData;
use crate::theme::ThemeMode;
use crate::ui_kit;

pub struct VectorScopeState {
    pub id: f32,
    pub iq: f32,
    pub i_alpha: f32,
    pub i_beta: f32,
    pub v_alpha: f32,
    pub v_beta: f32,
    pub max_current: f32,
}

impl Default for VectorScopeState {
    fn default() -> Self {
        Self {
            id: 0.02,
            iq: 1.25,
            i_alpha: 1.1,
            i_beta: 0.6,
            v_alpha: 4.5,
            v_beta: 2.2,
            max_current: 3.0,
        }
    }
}

impl VectorScopeState {
    pub fn update_from_telemetry(&mut self, data: &TelemetryData) {
        self.id = data.foc_id;
        self.iq = data.foc_iq;
        // Inverse Park approximation from rotor angle
        let theta_e = data.present_position * 7.0; // 7 pole pairs
        let cos_t = theta_e.cos();
        let sin_t = theta_e.sin();
        self.i_alpha = self.id * cos_t - self.iq * sin_t;
        self.i_beta = self.id * sin_t + self.iq * cos_t;

        // Commanded phase voltage vector
        self.v_alpha = data.phase_u;
        self.v_beta = (data.phase_u + 2.0 * data.phase_v) / 1.73205;
    }
}

pub fn render_vector_scopes(
    state: &mut VectorScopeState,
    ui: &mut Ui,
    theme: &ThemeMode,
) {
    let content_w = ui.available_width().max(320.0);

    ui_kit::workspace_header(
        ui,
        theme,
        content_w,
        "compass",
        "FOC Vector Scope",
        "Live Park/Clarke current vectors (Id/Iq, Iα/Iβ) and SVPWM 6-sector modulation hexagon.",
        None,
        |ui| {
            for &scale_a in &[12.0_f32, 6.0, 3.0, 1.5] {
                let active = (state.max_current - scale_a).abs() < 0.05;
                if ui_kit::compact_button(ui, theme, &format!("{scale_a:.1} A"), active).clicked() {
                    state.max_current = scale_a;
                }
            }
            ui.label(
                RichText::new("Scale:")
                    .size(11.5)
                    .color(theme.text_muted()),
            );
        },
    );

    ui.add_space(ui_kit::COL_GAP);

    egui::ScrollArea::vertical().show(ui, |ui| {
        render_vector_scopes_embedded(state, ui, theme, content_w);
    });
}

pub fn render_vector_scopes_embedded(
    state: &mut VectorScopeState,
    ui: &mut Ui,
    theme: &ThemeMode,
    content_w: f32,
) {
    ui_kit::two_column_split(
        ui,
        content_w,
        0.5,
            |ui, left_w| {
                let mag = (state.id * state.id + state.iq * state.iq).sqrt();
                let subtitle = format!(
                    "Id: {:.3} A · Iq: {:.3} A · |I|: {:.3} A",
                    state.id, state.iq, mag
                );
                ui_kit::section_card_titled(
                    ui,
                    theme,
                    left_w,
                    "Current Vector Scope (Park & Clarke)",
                    &subtitle,
                    |ui| {
                        ui.label(
                            RichText::new("Clarke Iα/Iβ")
                                .size(11.0)
                                .strong()
                                .color(theme.info()),
                        );
                        ui.add_space(8.0);
                        ui.label(
                            RichText::new("Park Id/Iq")
                                .size(11.0)
                                .strong()
                                .color(theme.warning()),
                        );
                    },
                    |ui, inner_w| {
                        let desired_size = Vec2::new(inner_w.max(180.0), 260.0);
                        let (rect, _) =
                            ui.allocate_exact_size(desired_size, egui::Sense::hover());
                        let painter = ui.painter_at(rect);

                        let center = rect.center();
                        let radius = (rect.height().min(rect.width())) * 0.42;

                        // Background & Grid
                        painter.circle_filled(center, radius, theme.base_100());
                        painter.circle_stroke(center, radius, Stroke::new(1.0, theme.base_300()));
                        painter.circle_stroke(
                            center,
                            radius * 0.5,
                            Stroke::new(1.0, theme.base_300()),
                        );

                        // Crosshair Axes (Id horizontal, Iq vertical)
                        painter.line_segment(
                            [
                                Pos2::new(center.x - radius, center.y),
                                Pos2::new(center.x + radius, center.y),
                            ],
                            Stroke::new(1.0, theme.base_300()),
                        );
                        painter.line_segment(
                            [
                                Pos2::new(center.x, center.y - radius),
                                Pos2::new(center.x, center.y + radius),
                            ],
                            Stroke::new(1.0, theme.base_300()),
                        );

                        // Draw Current Vector (Id, Iq)
                        let scale = radius / state.max_current.max(0.1);
                        let tip_x = (center.x + state.id * scale)
                            .clamp(center.x - radius, center.x + radius);
                        let tip_y = (center.y - state.iq * scale)
                            .clamp(center.y - radius, center.y + radius);
                        let vec_tip = Pos2::new(tip_x, tip_y);

                        painter.line_segment([center, vec_tip], Stroke::new(3.0, theme.warning()));
                        painter.circle_filled(vec_tip, 4.5, theme.warning());

                        // Clarke locus (Ialpha, Ibeta)
                        let clarke_tip = Pos2::new(
                            (center.x + state.i_alpha * scale)
                                .clamp(center.x - radius, center.x + radius),
                            (center.y - state.i_beta * scale)
                                .clamp(center.y - radius, center.y + radius),
                        );
                        painter.line_segment([center, clarke_tip], Stroke::new(1.5, theme.info()));
                        painter.circle_filled(clarke_tip, 3.5, theme.info());
                    },
                );
            },
            |ui, right_w| {
                let angle_rad = state
                    .v_beta
                    .atan2(state.v_alpha)
                    .rem_euclid(2.0 * std::f32::consts::PI);
                let sector = (angle_rad / (std::f32::consts::PI / 3.0)).floor() as u8 + 1;
                let subtitle = format!(
                    "Active Sector: S{} · Voltage Angle: {:.1}°",
                    sector,
                    angle_rad.to_degrees()
                );

                ui_kit::section_card_titled(
                    ui,
                    theme,
                    right_w,
                    "SVPWM 6-Sector Modulation Scope",
                    &subtitle,
                    |ui| {
                        ui.label(
                            RichText::new("Voltage Vector Vs")
                                .size(11.0)
                                .strong()
                                .color(theme.success()),
                        );
                    },
                    |ui, inner_w| {
                        let desired_size = Vec2::new(inner_w.max(180.0), 260.0);
                        let (rect, _) =
                            ui.allocate_exact_size(desired_size, egui::Sense::hover());
                        let painter = ui.painter_at(rect);

                        let center = rect.center();
                        let hex_radius = (rect.height().min(rect.width())) * 0.42;

                        // Compute 6 hexagon vertices
                        let mut vertices = [Pos2::ZERO; 6];
                        for (i, v) in vertices.iter_mut().enumerate() {
                            let theta = (i as f32) * std::f32::consts::PI / 3.0;
                            *v = Pos2::new(
                                center.x + hex_radius * theta.cos(),
                                center.y - hex_radius * theta.sin(),
                            );
                        }

                        // Subtle background disc + hexagon boundary
                        let inscribed_radius = hex_radius * 0.866025; // sqrt(3)/2
                        painter.circle_filled(center, inscribed_radius, theme.base_100());

                        for i in 0..6 {
                            let next = (i + 1) % 6;
                            painter.line_segment(
                                [vertices[i], vertices[next]],
                                Stroke::new(1.5, theme.secondary()),
                            );
                            painter.line_segment(
                                [center, vertices[i]],
                                Stroke::new(1.0, theme.base_300()),
                            );
                        }

                        // Inscribed linear circle
                        painter.circle_stroke(
                            center,
                            inscribed_radius,
                            Stroke::new(1.0, theme.text_muted()),
                        );

                        // Draw rotating Voltage Vector Vs
                        let v_scale = (inscribed_radius / 12.0).min(hex_radius);
                        let tip_x = (center.x + state.v_alpha * v_scale)
                            .clamp(center.x - hex_radius, center.x + hex_radius);
                        let tip_y = (center.y - state.v_beta * v_scale)
                            .clamp(center.y - hex_radius, center.y + hex_radius);
                        let v_tip = Pos2::new(tip_x, tip_y);

                        painter.line_segment([center, v_tip], Stroke::new(3.0, theme.success()));
                        painter.circle_filled(v_tip, 4.5, theme.success());
                    },
                );
            },
        );
}
