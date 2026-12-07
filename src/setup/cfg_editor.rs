//! Klipper-style `.cfg` Configuration Editor View.
//!
//! Structured and raw text editor for `barefoc.cfg` and `bareboot.cfg` with
//! on-disk Open / Load / Save / Save As, board-preset quick-load, and schema
//! validation via `parse_barefoc_cfg` / `parse_bareboot_cfg`.

use std::path::Path;
use egui::{CornerRadius, FontId, Frame, Margin, RichText, Stroke, TextFormat, Ui};
use egui::text::LayoutJob;
use barefoc_registers::MotorType;
use crate::bsp::discovery::DiscoveredBoard;
use crate::bsp::schema::{parse_bareboot_cfg, parse_barefoc_cfg};
use crate::icons;
use crate::theme::ThemeMode;

pub const DEFAULT_MINIATA_SAMPLE: &str = include_str!("../../../bareFOC/examples/miniata/barefoc.cfg");

#[derive(Debug, Clone)]
pub struct CfgEditorState {
    pub file_path: String,
    pub save_as_path: String,
    pub content: String,
    pub is_bareboot: bool,
    pub is_runtime_profile: bool,
    pub runtime_saved: bool,
    pub validation_status: String,
    pub inferred_summary: String,
    pub is_valid: bool,
    pub dirty: bool,
}

impl Default for CfgEditorState {
    fn default() -> Self {
        let mut state = Self {
            file_path: "bareFOC/examples/miniata/barefoc.cfg".to_string(),
            save_as_path: "bareFOC/examples/miniata/barefoc.custom.cfg".to_string(),
            content: DEFAULT_MINIATA_SAMPLE.to_string(),
            is_bareboot: false,
            is_runtime_profile: false,
            runtime_saved: false,
            validation_status: String::new(),
            inferred_summary: String::new(),
            is_valid: true,
            dirty: false,
        };
        state.validate();
        state
    }
}

impl CfgEditorState {
    /// Load a `barefoc.cfg` or `bareboot.cfg` file from disk and validate it.
    pub fn load_file(&mut self, path: &str) -> Result<(), String> {
        let data = std::fs::read_to_string(path)
            .map_err(|e| format!("Failed to read {path}: {e}"))?;
        self.file_path = path.to_string();
        self.save_as_path = path.to_string();
        self.content = data;
        self.is_bareboot = path.contains("bareboot")
            || (!self.content.contains("[motor_driver]") && self.content.contains("boot_window_ms"));
        self.dirty = false;
        self.validate();
        Ok(())
    }

    /// Load a `.cfg` buffer directly (e.g. from GitHub runtime fetch or WASM).
    pub fn load_raw(&mut self, display_path: &str, content: String) {
        self.file_path = display_path.to_string();
        self.save_as_path = display_path.to_string();
        self.content = content;
        self.is_bareboot = display_path.contains("bareboot")
            || (!self.content.contains("[motor_driver]") && self.content.contains("boot_window_ms"));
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
                .unwrap_or("barefoc.cfg");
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
            if self.is_runtime_profile && self.is_valid {
                self.runtime_saved = true;
            }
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

    /// Validate `self.content` using `parse_barefoc_cfg`, `parse_bareboot_cfg`, or `parse_runtime_cfg`.
    pub fn validate(&mut self) {
        let treat_as_runtime = self.content.contains("[identity]") && !self.content.contains("[board]");
        self.is_runtime_profile = treat_as_runtime;
        let treat_as_bareboot = self.is_bareboot
            || self.file_path.contains("bareboot")
            || (self.content.contains("boot_window_ms") && !self.content.contains("[motor_driver]"));

        if treat_as_runtime {
            match bare_bsp::parse_runtime_cfg(&self.content) {
                Ok(cfg) => {
                    self.is_valid = true;
                    self.validation_status = "Valid runtime INI profile".to_string();
                    let motor_types: Vec<String> = cfg
                        .motors
                        .iter()
                        .map(|m| m.motor_type.clone())
                        .collect();
                    self.inferred_summary = format!(
                        "Board: {} (0x{:04X}) | Node: {} | Sensor0: {} (0x{:02X}) | Motors: {}",
                        cfg.identity.board_name,
                        cfg.identity.model_number,
                        cfg.identity.node_id,
                        cfg.sensors[0].sensor_type,
                        cfg.sensors[0].addr_or_cs,
                        motor_types.join("/"),
                    );
                }
                Err(e) => {
                    self.is_valid = false;
                    self.validation_status = format!("Runtime INI validation error: {e}");
                    self.inferred_summary.clear();
                }
            }
        } else if treat_as_bareboot {
            match parse_bareboot_cfg(&self.content) {
                Ok(cfg) => {
                    self.is_valid = true;
                    self.validation_status = "Valid bareboot.cfg schema".to_string();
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
            match parse_barefoc_cfg(&self.content) {
                Ok(cfg) => {
                    self.is_valid = true;
                    self.validation_status = format!("Valid barefoc.cfg ({})", cfg.board.name);
                    let timer_str = cfg
                        .motor_driver
                        .values()
                        .next()
                        .map(|g| {
                            let preset_note =
                                bare_bsp::lookup_driver_preset(&g.driver_type)
                                    .map(|p| {
                                        if p.runtime_configurable {
                                            format!(
                                                " [{} HB, {} capable]",
                                                p.half_bridge_count,
                                                [MotorType::Bldc, MotorType::Dc, MotorType::Stepper]
                                                    .iter()
                                                    .filter(|t| p.supports(**t))
                                                    .map(|t| t.as_str().to_ascii_uppercase())
                                                    .collect::<Vec<_>>()
                                                    .join("|")
                                            )
                                        } else {
                                            " [Locked]".to_string()
                                        }
                                    })
                                    .unwrap_or_default();
                            format!(
                                "PWM: {} kHz ({}{})",
                                g.pwm_frequency_hz / 1000, g.driver_type, preset_note
                            )
                        })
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

pub fn render_cfg_editor(
    state: &mut CfgEditorState,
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
                RichText::new("Config Editor")
                    .size(18.0)
                    .strong()
                    .color(text_main),
            );
            if state.dirty {
                ui.label(RichText::new("(unsaved)").size(11.0).color(theme.warning()));
            }
        });
        ui.label(
            RichText::new("Open, edit, validate (with MCU/timer inference), and save Klipper-style barefoc.cfg or bareboot.cfg files.")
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
                let tb_w = ui.available_width().max(220.0);
                let input_w = (tb_w * 0.34).clamp(140.0, 260.0);
                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new("File:").color(text_muted));
                    ui.add(egui::TextEdit::singleline(&mut state.file_path).desired_width(input_w));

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

                    egui::ComboBox::from_id_salt("cfg_preset_quickload")
                        .selected_text("Quick-Load Board...")
                        .width(145.0)
                        .show_ui(ui, |ui| {
                            for entry in discovered_boards {
                                let label = format!("{} ({})", entry.config.board.name, entry.config.board.mcu);
                                if ui.selectable_label(false, label).clicked() {
                                    if let Some(path) = &entry.path {
                                        let p = path.to_string_lossy().to_string();
                                        let _ = state.load_file(&p);
                                    } else if let Some(raw) = &entry.raw_cfg {
                                        state.load_raw(
                                            &format!("bareFOC/examples/{}/barefoc.cfg", entry.config.board.name),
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
                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new("Save As:").color(text_muted));
                    ui.add(egui::TextEdit::singleline(&mut state.save_as_path).desired_width(input_w));
                    if ui.button("Save As").clicked() {
                        let target = state.save_as_path.clone();
                        if let Err(err) = state.save_as(&target) {
                            state.validation_status = err;
                            state.is_valid = false;
                        }
                    }

                    ui.checkbox(&mut state.is_bareboot, "bareboot.cfg mode");

                    let status_col = if state.is_valid { success_color } else { error_color };
                    ui.label(RichText::new(&state.validation_status).size(11.0).color(status_col));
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

        // Raw Text Editor with Klipper .cfg syntax highlighting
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
                        let mut layouter = |ui: &Ui, text: &dyn egui::TextBuffer, wrap_width: f32| {
                            let layout_job = highlight_cfg_layout(text.as_str(), theme, wrap_width);
                            ui.fonts_mut(|f| f.layout_job(layout_job))
                        };
                        let edit = egui::TextEdit::multiline(&mut state.content)
                            .font(egui::TextStyle::Monospace)
                            .desired_width(f32::INFINITY)
                            .desired_rows(22)
                            .layouter(&mut layouter);
                        if ui.add(edit).changed() {
                            state.dirty = true;
                            state.validate();
                        }
                    });
            });
    });
}

/// Builds a syntax-highlighted `LayoutJob` for Klipper `.cfg` using `ThemeMode` semantic tokens.
pub fn highlight_cfg_layout(text: &str, theme: &ThemeMode, wrap_width: f32) -> LayoutJob {
    let mut job = LayoutJob::default();
    job.wrap.max_width = wrap_width;

    let font = FontId::monospace(13.0);
    let fmt_default = TextFormat::simple(font.clone(), theme.base_content());
    let fmt_comment = TextFormat {
        italics: true,
        ..TextFormat::simple(font.clone(), theme.text_muted())
    };
    let fmt_section = TextFormat::simple(font.clone(), theme.primary());
    let fmt_key = TextFormat::simple(font.clone(), theme.info());
    let fmt_punct = TextFormat::simple(font.clone(), theme.text_muted());
    let fmt_string = TextFormat::simple(font.clone(), theme.success());
    let fmt_bool = TextFormat::simple(font.clone(), theme.accent());
    let fmt_number = TextFormat::simple(font, theme.warning());

    for line in text.split_inclusive('\n') {
        let trimmed = line.trim_start();
        let indent_len = line.len() - trimmed.len();
        if indent_len > 0 {
            job.append(&line[..indent_len], 0.0, fmt_default.clone());
        }

        if trimmed.starts_with('#') || trimmed.starts_with(';') {
            job.append(trimmed, 0.0, fmt_comment.clone());
            continue;
        }

        if trimmed.starts_with('[') {
            if let Some(comment_idx) = find_comment_start(trimmed) {
                job.append(&trimmed[..comment_idx], 0.0, fmt_section.clone());
                job.append(&trimmed[comment_idx..], 0.0, fmt_comment.clone());
            } else {
                job.append(trimmed, 0.0, fmt_section.clone());
            }
            continue;
        }

        if let Some(colon_idx) = find_unquoted_colon(trimmed) {
            job.append(&trimmed[..colon_idx], 0.0, fmt_key.clone());
            job.append(":", 0.0, fmt_punct.clone());
            let rest = &trimmed[colon_idx + 1..];
            highlight_cfg_value(
                rest,
                &mut job,
                &fmt_default,
                &fmt_comment,
                &fmt_punct,
                &fmt_string,
                &fmt_bool,
                &fmt_number,
            );
        } else if let Some(comment_idx) = find_comment_start(trimmed) {
            highlight_cfg_value(
                &trimmed[..comment_idx],
                &mut job,
                &fmt_default,
                &fmt_comment,
                &fmt_punct,
                &fmt_string,
                &fmt_bool,
                &fmt_number,
            );
            job.append(&trimmed[comment_idx..], 0.0, fmt_comment.clone());
        } else {
            highlight_cfg_value(
                trimmed,
                &mut job,
                &fmt_default,
                &fmt_comment,
                &fmt_punct,
                &fmt_string,
                &fmt_bool,
                &fmt_number,
            );
        }
    }

    job
}

fn find_comment_start(s: &str) -> Option<usize> {
    let mut in_double = false;
    let mut in_single = false;
    let mut escaped = false;
    let mut prev_ws = true;
    for (idx, ch) in s.char_indices() {
        if escaped {
            escaped = false;
            prev_ws = false;
            continue;
        }
        if in_double {
            if ch == '\\' {
                escaped = true;
            } else if ch == '"' {
                in_double = false;
            }
            prev_ws = false;
            continue;
        }
        if in_single {
            if ch == '\'' {
                in_single = false;
            }
            prev_ws = false;
            continue;
        }
        match ch {
            '"' => {
                in_double = true;
                prev_ws = false;
            }
            '\'' => {
                in_single = true;
                prev_ws = false;
            }
            '#' | ';' if prev_ws => return Some(idx),
            c if c.is_whitespace() => prev_ws = true,
            _ => prev_ws = false,
        }
    }
    None
}

fn find_unquoted_colon(s: &str) -> Option<usize> {
    let mut in_double = false;
    let mut in_single = false;
    let mut prev_ws = true;
    for (idx, ch) in s.char_indices() {
        match ch {
            '"' if !in_single => {
                in_double = !in_double;
                prev_ws = false;
            }
            '\'' if !in_double => {
                in_single = !in_single;
                prev_ws = false;
            }
            '#' | ';' if !in_double && !in_single && prev_ws => return None,
            ':' if !in_double && !in_single => return Some(idx),
            c if c.is_whitespace() => prev_ws = true,
            _ => prev_ws = false,
        }
    }
    None
}

#[allow(clippy::too_many_arguments)]
fn highlight_cfg_value(
    s: &str,
    job: &mut LayoutJob,
    fmt_default: &TextFormat,
    fmt_comment: &TextFormat,
    fmt_punct: &TextFormat,
    fmt_string: &TextFormat,
    fmt_bool: &TextFormat,
    fmt_number: &TextFormat,
) {
    let mut i = 0;
    let bytes = s.as_bytes();
    while i < bytes.len() {
        let ch = s[i..].chars().next().unwrap();
        let prev_is_ws = i == 0 || s[..i].chars().next_back().is_some_and(|c| c.is_whitespace());
        if (ch == '#' || ch == ';') && prev_is_ws {
            job.append(&s[i..], 0.0, fmt_comment.clone());
            break;
        } else if ch == '"' || ch == '\'' {
            let quote = ch;
            let start = i;
            i += ch.len_utf8();
            let mut escaped = false;
            while i < bytes.len() {
                let c = s[i..].chars().next().unwrap();
                i += c.len_utf8();
                if quote == '"' && !escaped && c == '\\' {
                    escaped = true;
                    continue;
                }
                if !escaped && c == quote {
                    break;
                }
                escaped = false;
            }
            job.append(&s[start..i], 0.0, fmt_string.clone());
        } else if ch == '[' || ch == ']' || ch == '{' || ch == '}' || ch == ',' {
            let end = i + ch.len_utf8();
            job.append(&s[i..end], 0.0, fmt_punct.clone());
            i = end;
        } else if ch.is_whitespace() {
            let start = i;
            while i < bytes.len() {
                let c = s[i..].chars().next().unwrap();
                if !c.is_whitespace() {
                    break;
                }
                i += c.len_utf8();
            }
            job.append(&s[start..i], 0.0, fmt_default.clone());
        } else {
            let start = i;
            while i < bytes.len() {
                let c = s[i..].chars().next().unwrap();
                if c.is_whitespace() || matches!(c, ',' | ']' | '}' | '"' | '\'') {
                    break;
                }
                i += c.len_utf8();
            }
            let token = &s[start..i];
            let fmt = if token.eq_ignore_ascii_case("true")
                || token.eq_ignore_ascii_case("false")
                || token.eq_ignore_ascii_case("yes")
                || token.eq_ignore_ascii_case("no")
            {
                fmt_bool
            } else if is_cfg_number(token) {
                fmt_number
            } else {
                fmt_string
            };
            job.append(token, 0.0, fmt.clone());
        }
    }
}

fn is_cfg_number(tok: &str) -> bool {
    let t = tok.trim_start_matches(['+', '-']);
    if t.is_empty() {
        return false;
    }
    if t.starts_with("0x") || t.starts_with("0X") || t.starts_with("0b") || t.starts_with("0o") {
        return t.len() > 2 && t[2..].chars().all(|c| c.is_ascii_hexdigit() || c == '_');
    }
    t.chars().next().is_some_and(|c| c.is_ascii_digit())
        && t.chars().all(|c| c.is_ascii_digit() || matches!(c, '.' | '_' | 'e' | 'E' | '+' | '-'))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_miniata_sample_validates_with_parse_barefoc_cfg() {
        let state = CfgEditorState::default();
        assert!(state.is_valid, "Default Miniata sample must validate: {}", state.validation_status);
        assert!(state.content.contains("PA12"));
        assert!(state.content.contains("PA15"));
        assert!(state.content.contains("!PA11"));
        assert!(state.content.contains("!PC15"));
        assert!(!state.inferred_summary.is_empty());
    }

    #[test]
    fn load_and_save_on_disk_roundtrip() {
        let dir = std::env::temp_dir().join("bareconfig_cfg_editor_test");
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let file = dir.join("barefoc.cfg");
        std::fs::write(&file, DEFAULT_MINIATA_SAMPLE).unwrap();

        let mut state = CfgEditorState::default();
        state.load_file(file.to_str().unwrap()).unwrap();
        assert!(state.is_valid);
        assert!(!state.dirty);

        let save_as = dir.join("custom.cfg");
        state.save_as(save_as.to_str().unwrap()).unwrap();
        assert!(save_as.is_file());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn cfg_syntax_highlighter_preserves_text_and_assigns_colors() {
        let sample = "# comment\n[board]\nname: miniata\nbaud: 250000\nbootloader: true\n";
        let theme = ThemeMode::ForestDark;
        let job = highlight_cfg_layout(sample, &theme, 800.0);
        assert_eq!(job.text, sample);
        assert!(job.sections.iter().any(|s| s.format.color == theme.text_muted()));
        assert!(job.sections.iter().any(|s| s.format.color == theme.primary()));
        assert!(job.sections.iter().any(|s| s.format.color == theme.info()));
        assert!(job.sections.iter().any(|s| s.format.color == theme.success()));
        assert!(job.sections.iter().any(|s| s.format.color == theme.warning()));
        assert!(job.sections.iter().any(|s| s.format.color == theme.accent()));
    }
}
