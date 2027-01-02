//! High-rate 60 FPS Oscilloscope using egui_plot with automated step-response benchmark.

use egui::{RichText, Stroke, Ui};
use egui_plot::{Legend, Line, Plot, PlotPoints};
use std::collections::VecDeque;

use bareconfig_core::engine::worker::{TelemetryData, WorkerCommand, WorkerHandles};
use crate::theme::ThemeMode;
use crate::ui_kit;

const MAX_HISTORY_POINTS: usize = 600; // ~10 seconds at 60 FPS

pub struct OscilloscopeState {
    pub paused: bool,
    pub show_position: bool,
    pub show_velocity: bool,
    pub show_current: bool,

    pub time_points: VecDeque<f64>,
    pub pos_actual: VecDeque<f64>,
    pub pos_target: VecDeque<f64>,
    pub vel_actual: VecDeque<f64>,
    pub vel_target: VecDeque<f64>,
    pub iq_actual: VecDeque<f64>,

    // Benchmark results
    pub benchmark_rise_time: Option<f32>,
    pub benchmark_settling_time: Option<f32>,
    pub benchmark_overshoot: Option<f32>,
}

impl Default for OscilloscopeState {
    fn default() -> Self {
        Self {
            paused: false,
            show_position: true,
            show_velocity: true,
            show_current: true,

            time_points: VecDeque::with_capacity(MAX_HISTORY_POINTS),
            pos_actual: VecDeque::with_capacity(MAX_HISTORY_POINTS),
            pos_target: VecDeque::with_capacity(MAX_HISTORY_POINTS),
            vel_actual: VecDeque::with_capacity(MAX_HISTORY_POINTS),
            vel_target: VecDeque::with_capacity(MAX_HISTORY_POINTS),
            iq_actual: VecDeque::with_capacity(MAX_HISTORY_POINTS),

            benchmark_rise_time: None,
            benchmark_settling_time: None,
            benchmark_overshoot: None,
        }
    }
}

impl OscilloscopeState {
    pub fn push_sample(&mut self, data: &TelemetryData) {
        if self.paused {
            return;
        }

        if self.time_points.len() >= MAX_HISTORY_POINTS {
            self.time_points.pop_front();
            self.pos_actual.pop_front();
            self.pos_target.pop_front();
            self.vel_actual.pop_front();
            self.vel_target.pop_front();
            self.iq_actual.pop_front();
        }

        self.time_points.push_back(data.timestamp_s);
        self.pos_actual.push_back(data.present_position as f64);
        self.pos_target.push_back(data.goal_position as f64);
        self.vel_actual.push_back(data.present_velocity as f64);
        self.vel_target.push_back(data.goal_velocity as f64);
        self.iq_actual.push_back(data.foc_iq as f64);
    }

    pub fn set_benchmark_results(
        &mut self,
        rise_ms: Option<f32>,
        settling_ms: Option<f32>,
        overshoot: Option<f32>,
    ) {
        self.benchmark_rise_time = rise_ms;
        self.benchmark_settling_time = settling_ms;
        self.benchmark_overshoot = overshoot;
    }

    fn clear_buffers(&mut self) {
        self.time_points.clear();
        self.pos_actual.clear();
        self.pos_target.clear();
        self.vel_actual.clear();
        self.vel_target.clear();
        self.iq_actual.clear();
    }
}

pub fn render_oscilloscope(
    state: &mut OscilloscopeState,
    ui: &mut Ui,
    worker: &WorkerHandles,
    theme: &ThemeMode,
    node_id: u8,
) {
    let _ = render_oscilloscope_ex(state, ui, worker, theme, false, node_id);
}

/// Renders the live oscilloscope. When `compact` is true (docked drawer under Drive),
/// uses a single slim toolbar row with an `Expand` button and returns `true` if clicked.
pub fn render_oscilloscope_ex(
    state: &mut OscilloscopeState,
    ui: &mut Ui,
    worker: &WorkerHandles,
    theme: &ThemeMode,
    compact: bool,
    node_id: u8,
) -> bool {
    let mut expand_clicked = false;
    let text_main = theme.base_content();

    if compact {
        // Slim single-row docked toolbar
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("Live Scope").size(12.0).strong().color(text_main));
            ui.add_space(4.0);

            ui.checkbox(&mut state.show_position, RichText::new("Pos").size(11.0));
            ui.checkbox(&mut state.show_velocity, RichText::new("Vel").size(11.0));
            ui.checkbox(&mut state.show_current, RichText::new("Iq").size(11.0));

            ui.add_space(4.0);
            let pause_label = if state.paused { "Resume" } else { "Pause" };
            if ui_kit::compact_button(ui, theme, pause_label, state.paused).clicked() {
                state.paused = !state.paused;
            }
            if ui_kit::compact_button(ui, theme, "Clear", false).clicked() {
                state.clear_buffers();
            }
            if ui_kit::compact_button(ui, theme, "Step +90°", false).clicked() {
                worker.send(WorkerCommand::RunStepBenchmark {
                    node_id,
                    step_rad: core::f32::consts::FRAC_PI_2,
                });
            }

            if let (Some(rise), Some(settling), Some(overshoot)) = (
                state.benchmark_rise_time,
                state.benchmark_settling_time,
                state.benchmark_overshoot,
            ) {
                ui.label(
                    RichText::new(format!(
                        "· Rise {rise:.0}ms · Settle {settling:.0}ms · OS {overshoot:.1}%"
                    ))
                    .monospace()
                    .size(10.5)
                    .color(theme.success()),
                );
            }

            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui_kit::compact_button(ui, theme, "Expand", false).clicked() {
                    expand_clicked = true;
                }
            });
        });

        ui.add_space(4.0);
        let height = ui.available_height().max(90.0);
        render_plot(state, ui, theme, "foc_telemetry_plot_docked", height);
        return expand_clicked;
    }

    // Full-page unified Telemetry Oscilloscope
    let content_w = ui.available_width().max(320.0);
    let benchmark_status = match (
        state.benchmark_rise_time,
        state.benchmark_settling_time,
        state.benchmark_overshoot,
    ) {
        (Some(rise), Some(settling), Some(overshoot)) => Some((
            format!(
                "Step Benchmark · Rise {rise:.1} ms · Settling {settling:.1} ms · Overshoot {overshoot:.1}%"
            ),
            theme.success(),
        )),
        _ if state.paused => Some((
            "Stream paused — live telemetry capture is frozen.".to_string(),
            theme.warning(),
        )),
        _ => None,
    };

    let status_ref = benchmark_status.as_ref().map(|(s, c)| (s.as_str(), *c));
    ui_kit::workspace_header(
        ui,
        theme,
        content_w,
        "chart-square",
        "Telemetry Oscilloscope",
        "Real-time 60 FPS position, velocity & Iq traces with automated step-response benchmark.",
        status_ref,
        |ui| {
            if ui_kit::primary_button(ui, theme, "Inject Step (+90°)", true).clicked() {
                worker.send(WorkerCommand::RunStepBenchmark {
                    node_id,
                    step_rad: core::f32::consts::FRAC_PI_2,
                });
            }
            let pause_label = if state.paused { "Resume" } else { "Pause" };
            if ui_kit::secondary_button(ui, theme, pause_label, true).clicked() {
                state.paused = !state.paused;
            }
            if ui_kit::secondary_button(ui, theme, "Clear", !state.time_points.is_empty()).clicked()
            {
                state.clear_buffers();
            }
        },
    );

    ui.add_space(ui_kit::COL_GAP);

    ui_kit::section_card(ui, theme, content_w, |ui, _inner_w| {
        ui.horizontal_wrapped(|ui| {
            ui.label(
                RichText::new("Traces:")
                    .size(12.0)
                    .strong()
                    .color(theme.text_muted()),
            );
            ui.checkbox(
                &mut state.show_position,
                RichText::new("Position (°)").size(12.0),
            );
            ui.checkbox(
                &mut state.show_velocity,
                RichText::new("Velocity (°/s)").size(12.0),
            );
            ui.checkbox(
                &mut state.show_current,
                RichText::new("Current Iq (A)").size(12.0),
            );
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.label(
                    RichText::new(format!("{} samples", state.time_points.len()))
                        .monospace()
                        .size(11.0)
                        .color(theme.text_muted()),
                );
            });
        });

        ui.add_space(8.0);
        ui.separator();
        ui.add_space(8.0);

        let height = (ui.available_height() - 4.0).max(260.0);
        render_plot(state, ui, theme, "foc_telemetry_plot", height);
    });

    expand_clicked
}

fn render_plot(
    state: &OscilloscopeState,
    ui: &mut Ui,
    theme: &ThemeMode,
    plot_id: &str,
    height: f32,
) {
    Plot::new(plot_id)
        .legend(Legend::default())
        .height(height)
        .allow_zoom(true)
        .allow_drag(true)
        .show(ui, |plot_ui| {
            if state.time_points.is_empty() {
                return;
            }

            let t_base = *state.time_points.front().unwrap_or(&0.0);

            if state.show_position {
                let actual_pts: Vec<[f64; 2]> = state
                    .time_points
                    .iter()
                    .zip(state.pos_actual.iter())
                    .map(|(&t, &y)| [t - t_base, y.to_degrees()])
                    .collect();
                plot_ui.line(
                    Line::new("Present Position (°)", PlotPoints::new(actual_pts))
                        .stroke(Stroke::new(2.0, theme.info())),
                );

                let target_pts: Vec<[f64; 2]> = state
                    .time_points
                    .iter()
                    .zip(state.pos_target.iter())
                    .map(|(&t, &y)| [t - t_base, y.to_degrees()])
                    .collect();
                plot_ui.line(
                    Line::new("Goal Position (°)", PlotPoints::new(target_pts))
                        .stroke(Stroke::new(1.5, theme.secondary()))
                        .style(egui_plot::LineStyle::Dashed { length: 6.0 }),
                );
            }

            if state.show_velocity {
                let vel_pts: Vec<[f64; 2]> = state
                    .time_points
                    .iter()
                    .zip(state.vel_actual.iter())
                    .map(|(&t, &y)| [t - t_base, y.to_degrees()])
                    .collect();
                plot_ui.line(
                    Line::new("Present Velocity (°/s)", PlotPoints::new(vel_pts))
                        .stroke(Stroke::new(1.5, theme.success())),
                );
            }

            if state.show_current {
                let iq_pts: Vec<[f64; 2]> = state
                    .time_points
                    .iter()
                    .zip(state.iq_actual.iter())
                    .map(|(&t, &y)| [t - t_base, y])
                    .collect();
                plot_ui.line(
                    Line::new("Iq Current", PlotPoints::new(iq_pts))
                        .stroke(Stroke::new(1.5, theme.warning())),
                );
            }
        });
}
