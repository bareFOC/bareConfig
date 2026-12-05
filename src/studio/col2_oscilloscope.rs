//! High-rate 60 FPS Oscilloscope using egui_plot with automated step-response benchmark.

use egui::{RichText, Stroke, Ui};
use egui_plot::{Legend, Line, Plot, PlotPoints};
use std::collections::VecDeque;

use crate::engine::worker::{TelemetryData, WorkerCommand, WorkerHandles};
use crate::theme::ThemeMode;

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

    pub fn set_benchmark_results(&mut self, rise_ms: f32, settling_ms: f32, overshoot: f32) {
        self.benchmark_rise_time = Some(rise_ms);
        self.benchmark_settling_time = Some(settling_ms);
        self.benchmark_overshoot = Some(overshoot);
    }
}

pub fn render_oscilloscope(
    state: &mut OscilloscopeState,
    ui: &mut Ui,
    worker: &WorkerHandles,
    theme: &ThemeMode,
) {
    ui.heading("Real-Time 60 FPS Telemetry Oscilloscope");

    // Controls bar
    ui.horizontal_wrapped(|ui| {
        ui.checkbox(&mut state.show_position, "Position (rad)");
        ui.checkbox(&mut state.show_velocity, "Velocity (rad/s)");
        ui.checkbox(&mut state.show_current, "Current Iq (A)");

        ui.add_space(8.0);
        let pause_label = if state.paused { "Resume Stream" } else { "Pause" };
        if ui.add_sized([96.0, 34.0], egui::Button::new(pause_label)).clicked() {
            state.paused = !state.paused;
        }

        if ui.add_sized([96.0, 34.0], egui::Button::new("Clear Scope")).clicked() {
            state.time_points.clear();
            state.pos_actual.clear();
            state.pos_target.clear();
            state.vel_actual.clear();
            state.vel_target.clear();
            state.iq_actual.clear();
        }

        ui.add_space(8.0);
        if ui
            .add_sized(
                [210.0, 34.0],
                egui::Button::new(RichText::new("Inject Step Response (+1.0 rad)").strong().color(theme.info())),
            )
            .clicked()
        {
            worker.send(WorkerCommand::RunStepBenchmark {
                node_id: 1,
                step_rad: 1.0,
            });
        }
    });

    // Benchmark summary metrics card
    if let (Some(rise), Some(settling), Some(overshoot)) = (
        state.benchmark_rise_time,
        state.benchmark_settling_time,
        state.benchmark_overshoot,
    ) {
        ui.add_space(4.0);
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new("Step Benchmark:").strong().color(theme.success()));
                ui.label(format!("Rise Time: {rise:.1} ms"));
                ui.separator();
                ui.label(format!("Settling Time: {settling:.1} ms"));
                ui.separator();
                ui.label(format!("Overshoot: {overshoot:.1} %"));
            });
        });
    }

    ui.add_space(6.0);

    // egui_plot Viewport
    let height = ui.available_height().max(100.0);
    Plot::new("foc_telemetry_plot")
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
                let actual_pts: Vec<[f64; 2]> = state.time_points.iter()
                    .zip(state.pos_actual.iter())
                    .map(|(&t, &y)| [t - t_base, y])
                    .collect();
                plot_ui.line(Line::new("Present Position", PlotPoints::new(actual_pts))
                    .stroke(Stroke::new(2.0, theme.info())));

                let target_pts: Vec<[f64; 2]> = state.time_points.iter()
                    .zip(state.pos_target.iter())
                    .map(|(&t, &y)| [t - t_base, y])
                    .collect();
                plot_ui.line(Line::new("Goal Position", PlotPoints::new(target_pts))
                    .stroke(Stroke::new(1.5, theme.secondary()))
                    .style(egui_plot::LineStyle::Dashed { length: 6.0 }));
            }

            if state.show_velocity {
                let vel_pts: Vec<[f64; 2]> = state.time_points.iter()
                    .zip(state.vel_actual.iter())
                    .map(|(&t, &y)| [t - t_base, y])
                    .collect();
                plot_ui.line(Line::new("Present Velocity", PlotPoints::new(vel_pts))
                    .stroke(Stroke::new(1.5, theme.success())));
            }

            if state.show_current {
                let iq_pts: Vec<[f64; 2]> = state.time_points.iter()
                    .zip(state.iq_actual.iter())
                    .map(|(&t, &y)| [t - t_base, y])
                    .collect();
                plot_ui.line(Line::new("Iq Current", PlotPoints::new(iq_pts))
                    .stroke(Stroke::new(1.5, theme.warning())));
            }
        });
}
