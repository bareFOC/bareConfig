//! TOML Configuration Editor View.
//!
//! Structured and raw text editor for `barefoc.toml` and `bareboot.toml` with
//! on-disk Open / Load / Save / Save As, board-preset quick-load, and schema
//! validation via `parse_barefoc_toml` / `parse_bareboot_toml`.

use std::path::Path;
use egui::{CornerRadius, Frame, Margin, RichText, Stroke, Ui};
use crate::bsp::discovery::DiscoveredBoard;
use crate::bsp::schema::{parse_bareboot_toml, parse_barefoc_toml};
use crate::icons;
use crate::theme::ThemeMode;

pub const DEFAULT_MINIATA_SAMPLE: &str = include_str!("../../../bareFOC/examples/miniata/barefoc.toml");

#[derive(Debug, Clone)]
pub struct TomlEditorState {
    pub file_path: String,
    pub save_as_path: String,
    pub content: String,
    pub is_bareboot: bool,
    pub validation_status: String,
    pub inferred_summary: String,
    pub is_valid: bool,
    pub dirty: bool,
}

impl Default for TomlEditorState {
    fn default() -> Self {
        let mut state = Self {
            file_path: "bareFOC/examples/miniata/barefoc.toml".to_string(),
            save_as_path: "bareFOC/examples/miniata/barefoc.custom.toml".to_string(),
            content: DEFAULT_MINIATA_SAMPLE.to_string(),
            is_bareboot: false,
            validation_status: String::new(),
            inferred_summary: String::new(),
            is_valid: true,
            dirty: false,
        };
        state.validate();
        state
    }
}

impl TomlEditorState {
    /// Load a `barefoc.toml` or `bareboot.toml` file from disk and validate it.
    pub fn load_file(&mut self, path: &str) -> Result<(), String> {
        let data = std::fs::read_to_string(path)
            .map_err(|e| format!("Failed to read {path}: {e}"))?;
        self.file_path = path.to_string();
        self.save_as_path = path.to_string();
        self.content = data;
        self.is_bareboot = path.contains("bareboot")
            || (!self.content.contains("[gate_driver]") && self.content.contains("boot_window_ms"));
        self.dirty = false;
        self.validate();
        Ok(())
    }

    /// Load a TOML buffer directly (e.g. from GitHub runtime fetch or WASM).
    pub fn load_raw(&mut self, display_path: &str, content: String) {
        self.file_path = display_path.to_string();
        self.save_as_path = display_path.to_string();
        self.content = content;
        self.is_bareboot = display_path.contains("bareboot")
            || (!self.content.contains("[gate_driver]") && self.content.contains("boot_window_ms"));
        self.dirty = false;
        self.validate();
    }

    /// Save the current editor buffer to `self.file_path` (or trigger browser download on WASM).
    pub fn save_file(&mut self) -> Result<(), String> {
        let path = self.file_path.trim().to_string();
        if path.is_empty() {
            return Err("File path cannot be empty".to_string());
        }
        #[cfg(target_arch = "wasm32")]
        {
            let filename = Path::new(&path)
                .file_name()
                .and_then(|s| s.to_str())
                .unwrap_or("barefoc.toml");
            crate::bsp::discovery::trigger_browser_download(filename, &self.content)?;
            self.dirty = false;
            self.validate();
            self.validation_status = format!("Downloaded {filename}");
            return Ok(());
        }
        #[cfg(not(target_arch = "wasm32"))]
        {
            if let Some(parent) = Path::new(&path).parent() {
                if !parent.as_os_str().is_empty() {
                    let _ = std::fs::create_dir_all(parent);
                }
            }
            std::fs::write(&path, &self.content)
                .map_err(|e| format!("Save failed ({path}): {e}"))?;
            self.dirty = false;
            self.validate();
            self.validation_status = format!("Saved to {path}");
            Ok(())
        }
    }

    /// Save the current editor buffer to a new path and make it the active file.
    pub fn save_as(&mut self, new_path: &str) -> Result<(), String> {
        let trimmed = new_path.trim();
        if trimmed.is_empty() {
            return Err("Save As path cannot be empty".to_string());
        }
        self.file_path = trimmed.to_string();
        self.save_file()
    }

    /// Validate `self.content` using `parse_barefoc_toml` or `parse_bareboot_toml`.
    pub fn validate(&mut self) {
        let treat_as_bareboot = self.is_bareboot
            || self.file_path.contains("bareboot")
            || (self.content.contains("boot_window_ms") && !self.content.contains("[gate_driver]"));

        if treat_as_bareboot {
            match parse_bareboot_toml(&self.content) {
                Ok(cfg) => {
                    self.is_valid = true;
                    self.validation_status = "Valid bareboot.toml schema".to_string();
                    self.inferred_summary = format!(
                        "MCU: {} ({}) | Clock: {} MHz | Flash: {} KB | RAM: {} KB",
                        cfg.board.mcu,
                        cfg.board.family,
                        cfg.board.system_clock_hz / 1_000_000,
                        cfg.memory.flash_size.unwrap_or(0) / 1024,
                        cfg.memory.ram_size.unwrap_or(0) / 1024
                    );
                }
                Err(e) => {
                    self.is_valid = false;
                    self.validation_status = format!("BareBoot validation error: {e}");
                    self.inferred_summary.clear();
                }
            }
        } else {
            match parse_barefoc_toml(&self.content) {
                Ok(cfg) => {
                    self.is_valid = true;
                    self.validation_status = format!("Valid barefoc.toml ({})", cfg.board.name);
                    let timer_str = cfg
                        .primary_gate_driver()
                        .map(|(_, g)| format!("PWM: {} kHz ({})", g.pwm_frequency_hz / 1000, g.driver_type))
                        .unwrap_or_else(|| "PWM: auto".to_string());
                    let mem_str = format!(
                        "Flash {}KB / App 0x{:08X}",
                        cfg.memory.flash_size / 1024,
                        cfg.memory.app_origin
                    );
                    self.inferred_summary = format!(
                        "MCU: {} | {} | {} | Sensors: {}",
                        cfg.board.mcu,
                        mem_str,
                        timer_str,
                        cfg.sensor.len()
                    );
                }
                Err(e) => {
                    self.is_valid = false;
                    self.validation_status = format!("BareFOC validation error: {e}");
                    self.inferred_summary.clear();
                }
            }
        }
    }
}

pub fn render_toml_editor(
    state: &mut TomlEditorState,
    ui: &mut Ui,
    theme: &ThemeMode,
    discovered_boards: &[DiscoveredBoard],
) {
    let bg_card = theme.bg_surface();
    let border_color = theme.border();
    let text_main = theme.text_primary();
    let text_muted = theme.text_muted();
    let accent_cyan = theme.accent_barefoc();
    let success_color = theme.success();
    let error_color = theme.error();

    ui.vertical(|ui| {
        ui.horizontal(|ui| {
            icons::render_icon(ui, "document-text", 20.0, accent_cyan);
            ui.add_space(6.0);
            ui.heading(
                RichText::new("TOML Project Configuration Editor")
                    .size(18.0)
                    .strong()
                    .color(text_main),
            );
            if state.dirty {
                ui.label(RichText::new("(unsaved)").size(11.0).color(theme.warning()));
            }
        });
        ui.label(
            RichText::new("Open, edit, validate (with MCU/timer inference), and save barefoc.toml or bareboot.toml files.")
                .size(12.0)
                .color(text_muted),
        );
        ui.add_space(8.0);

        // File controls toolbar
        Frame::new()
            .fill(bg_card)
            .stroke(Stroke::new(1.0, border_color))
            .corner_radius(CornerRadius::same(6))
            .inner_margin(Margin::symmetric(10, 8))
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(RichText::new("File:").color(text_muted));
                    ui.add(egui::TextEdit::singleline(&mut state.file_path).desired_width(280.0));

                    if ui.button("Open / Load").clicked() {
                        let path = state.file_path.clone();
                        if let Err(err) = state.load_file(&path) {
                            state.validation_status = err;
                            state.is_valid = false;
                        }
                    }

                    if ui.button("Save").clicked() {
                        if let Err(err) = state.save_file() {
                            state.validation_status = err;
                            state.is_valid = false;
                        }
                    }

                    if ui.button("Validate").clicked() {
                        state.validate();
                    }

                    egui::ComboBox::from_id_salt("toml_preset_quickload")
                        .selected_text("Quick-Load Board...")
                        .width(150.0)
                        .show_ui(ui, |ui| {
                            for entry in discovered_boards {
                                let label = format!("{} ({})", entry.config.board.name, entry.config.board.mcu);
                                if ui.selectable_label(false, label).clicked() {
                                    if let Some(path) = &entry.path {
                                        let p = path.to_string_lossy().to_string();
                                        let _ = state.load_file(&p);
                                    } else if let Some(raw) = &entry.raw_toml {
                                        state.load_raw(
                                            &format!("bareFOC/examples/{}/barefoc.toml", entry.config.board.name),
                                            raw.clone(),
                                        );
                                    } else {
                                        state.content = DEFAULT_MINIATA_SAMPLE.to_string();
                                        state.is_bareboot = false;
                                        state.validate();
                                    }
                                }
                            }
                        });
                });

                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    ui.label(RichText::new("Save As:").color(text_muted));
                    ui.add(egui::TextEdit::singleline(&mut state.save_as_path).desired_width(260.0));
                    if ui.button("Save As").clicked() {
                        let target = state.save_as_path.clone();
                        if let Err(err) = state.save_as(&target) {
                            state.validation_status = err;
                            state.is_valid = false;
                        }
                    }

                    ui.checkbox(&mut state.is_bareboot, "bareboot.toml mode");

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let status_col = if state.is_valid { success_color } else { error_color };
                        ui.label(RichText::new(&state.validation_status).size(11.0).color(status_col));
                    });
                });

                if !state.inferred_summary.is_empty() {
                    ui.add_space(4.0);
                    ui.label(
                        RichText::new(&state.inferred_summary)
                            .size(11.0)
                            .monospace()
                            .color(accent_cyan),
                    );
                }
            });

        ui.add_space(8.0);

        // Raw Text Editor
        let editor_h = (ui.available_height() - 16.0).max(200.0);
        Frame::new()
            .fill(theme.bg_base())
            .stroke(Stroke::new(1.0, border_color))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(8))
            .show(ui, |ui| {
                egui::ScrollArea::vertical()
                    .max_height(editor_h)
                    .show(ui, |ui| {
                        let edit = egui::TextEdit::multiline(&mut state.content)
                            .font(egui::TextStyle::Monospace)
                            .desired_width(f32::INFINITY)
                            .desired_rows(22);
                        if ui.add(edit).changed() {
                            state.dirty = true;
                            state.validate();
                        }
                    });
            });
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_miniata_sample_validates_with_parse_barefoc_toml() {
        let state = TomlEditorState::default();
        assert!(state.is_valid, "Default Miniata sample must validate: {}", state.validation_status);
        assert!(state.content.contains("PA12"));
        assert!(state.content.contains("PA15"));
        assert!(state.content.contains("!PA11"));
        assert!(state.content.contains("!PC15"));
        assert!(!state.inferred_summary.is_empty());
    }

    #[test]
    fn load_and_save_on_disk_roundtrip() {
        let dir = std::env::temp_dir().join("bareconfig_toml_editor_test");
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let file = dir.join("barefoc.toml");
        std::fs::write(&file, DEFAULT_MINIATA_SAMPLE).unwrap();

        let mut state = TomlEditorState::default();
        state.load_file(file.to_str().unwrap()).unwrap();
        assert!(state.is_valid);
        assert!(!state.dirty);

        let save_as = dir.join("custom.toml");
        state.save_as(save_as.to_str().unwrap()).unwrap();
        assert!(save_as.is_file());
        let _ = std::fs::remove_dir_all(&dir);
    }
}
