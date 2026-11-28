//! FOC Vector Scope (Clarke/Park transforms) and SVPWM 6-Sector Hexagon visualizer.

use egui::{Color32, Pos2, RichText, Stroke, Ui, Vec2};
use crate::engine::worker::TelemetryData;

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
) {
    ui.heading("FOC Vector & Modulation Scopes");

    egui::ScrollArea::vertical().show(ui, |ui| {
        // Upper Scope: Id / Iq and Ialpha / Ibeta Vector Scope
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.label(RichText::new("Current Vector Scope (Park & Clarke)").strong());
            ui.label(format!("Id: {:.3} A | Iq: {:.3} A | |I|: {:.3} A", state.id, state.iq, (state.id * state.id + state.iq * state.iq).sqrt()));

            let desired_size = Vec2::new(ui.available_width().max(180.0), 160.0);
            let (rect, _) = ui.allocate_exact_size(desired_size, egui::Sense::hover());
            let painter = ui.painter_at(rect);

            let center = rect.center();
            let radius = rect.height() * 0.42;

            // Background & Grid
            painter.circle_filled(center, radius, Color32::from_rgb(22, 26, 32));
            painter.circle_stroke(center, radius, Stroke::new(1.0, Color32::from_rgb(50, 58, 70)));
            painter.circle_stroke(center, radius * 0.5, Stroke::new(1.0, Color32::from_rgb(38, 44, 54)));

            // Crosshair Axes (Id horizontal, Iq vertical)
            painter.line_segment([Pos2::new(center.x - radius, center.y), Pos2::new(center.x + radius, center.y)], Stroke::new(1.0, Color32::from_rgb(60, 70, 85)));
            painter.line_segment([Pos2::new(center.x, center.y - radius), Pos2::new(center.x, center.y + radius)], Stroke::new(1.0, Color32::from_rgb(60, 70, 85)));

            // Draw Current Vector (Id, Iq)
            let scale = radius / state.max_current.max(0.1);
            let tip_x = center.x + state.id * scale;
            let tip_y = center.y - state.iq * scale;
            let vec_tip = Pos2::new(tip_x, tip_y);

            painter.line_segment([center, vec_tip], Stroke::new(3.0, Color32::from_rgb(255, 180, 50)));
            painter.circle_filled(vec_tip, 4.0, Color32::from_rgb(255, 220, 100));

            // Clarke locus (Ialpha, Ibeta)
            let clarke_tip = Pos2::new(center.x + state.i_alpha * scale, center.y - state.i_beta * scale);
            painter.line_segment([center, clarke_tip], Stroke::new(1.5, Color32::from_rgb(0, 180, 255)));
            painter.circle_filled(clarke_tip, 3.0, Color32::from_rgb(0, 220, 255));
        });

        ui.add_space(8.0);

        // Lower Scope: SVPWM 6-Sector Hexagon Scope
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.label(RichText::new("SVPWM 6-Sector Modulation Scope").strong());

            let angle_rad = state.v_beta.atan2(state.v_alpha).rem_euclid(2.0 * std::f32::consts::PI);
            let sector = (angle_rad / (std::f32::consts::PI / 3.0)).floor() as u8 + 1;
            ui.label(format!("Active Sector: S{} | Voltage Angle: {:.1} deg", sector, angle_rad.to_degrees()));

            let desired_size = Vec2::new(ui.available_width().max(180.0), 180.0);
            let (rect, _) = ui.allocate_exact_size(desired_size, egui::Sense::hover());
            let painter = ui.painter_at(rect);

            let center = rect.center();
            let hex_radius = rect.height() * 0.42;

            // Compute 6 hexagon vertices
            let mut vertices = [Pos2::ZERO; 6];
            for i in 0..6 {
                let theta = (i as f32) * std::f32::consts::PI / 3.0;
                vertices[i] = Pos2::new(
                    center.x + hex_radius * theta.cos(),
                    center.y - hex_radius * theta.sin(),
                );
            }

            // Draw hexagon boundary
            for i in 0..6 {
                let next = (i + 1) % 6;
                painter.line_segment([vertices[i], vertices[next]], Stroke::new(1.5, Color32::from_rgb(60, 80, 110)));
                // Radial lines from center to vertices
                painter.line_segment([center, vertices[i]], Stroke::new(1.0, Color32::from_rgb(40, 50, 70)));
            }

            // Inscribed linear circle
            let inscribed_radius = hex_radius * 0.866025; // sqrt(3)/2
            painter.circle_stroke(center, inscribed_radius, Stroke::new(1.0, Color32::from_rgb(70, 75, 90)));

            // Draw rotating Voltage Vector Vs
            let _v_mag = (state.v_alpha * state.v_alpha + state.v_beta * state.v_beta).sqrt();
            let v_scale = (inscribed_radius / 12.0).min(hex_radius);
            let tip_x = center.x + state.v_alpha * v_scale;
            let tip_y = center.y - state.v_beta * v_scale;
            let v_tip = Pos2::new(tip_x, tip_y);

            painter.line_segment([center, v_tip], Stroke::new(3.0, Color32::from_rgb(40, 200, 120)));
            painter.circle_filled(v_tip, 4.0, Color32::from_rgb(100, 255, 160));
        });
    });
}
