//! Phosphor Icons (`Fill` variant) loader and lookup helpers.
//!
//! Uses `egui-phosphor` font glyphs directly so zero custom SVG files need to be
//! maintained, icons inherit text color/DPI scaling automatically, and buttons
//! render with zero image-loader overhead.

use egui::{Align2, Color32, FontId, Rect, Response, RichText, Ui, Vec2};
use egui_phosphor::variants::fill as ph;

/// Register Phosphor Fill icon font with the given `egui::Context`.
pub fn install_loaders(ctx: &egui::Context) {
    let mut fonts = egui::FontDefinitions::default();
    fonts.font_data.insert(
        "phosphor".to_owned(),
        egui::FontData::from_static(egui_phosphor::Variant::Fill.font_bytes()).into(),
    );
    if let Some(family) = fonts.families.get_mut(&egui::FontFamily::Proportional) {
        family.push("phosphor".to_owned());
    }
    if let Some(family) = fonts.families.get_mut(&egui::FontFamily::Monospace) {
        family.push("phosphor".to_owned());
    }
    ctx.set_fonts(fonts);
}

/// Map a logical bareConfig icon name to its Phosphor Fill glyph.
pub fn glyph(name: &str) -> &'static str {
    match name {
        "cpu" => ph::CPU,
        "bolt" => ph::LIGHTNING,
        "danger-circle" => ph::WARNING_CIRCLE,
        "check-circle" => ph::CHECK_CIRCLE,
        "chart-square" => ph::CHART_BAR,
        "tuning-square" | "sliders" => ph::SLIDERS_HORIZONTAL,
        "compass" => ph::COMPASS,
        "clipboard-list" => ph::CLIPBOARD_TEXT,
        "code" => ph::CODE,
        "link" => ph::LINK,
        "document-text" => ph::FILE_TEXT,
        "folder" => ph::FOLDER,
        "add-circle" => ph::PLUS_CIRCLE,
        "copy" => ph::COPY,
        "server" => ph::HARD_DRIVES,
        "shield-check" => ph::SHIELD_CHECK,
        "play" => ph::PLAY,
        "stop" => ph::STOP,
        "refresh" => ph::ARROWS_CLOCKWISE,
        "settings" => ph::GEAR,
        "sun" => ph::SUN,
        "moon" => ph::MOON,
        "github" => ph::GITHUB_LOGO,
        "monitor" => ph::MONITOR,
        "skull" => ph::SKULL,
        "robot" => ph::ROBOT,
        _ => ph::CPU,
    }
}

/// Build a `RichText` containing the named Phosphor Fill glyph.
pub fn icon_text(name: &str, size: f32, color: Color32) -> RichText {
    RichText::new(glyph(name)).size(size).color(color)
}

/// Render a standalone Phosphor Fill icon with custom size and tint.
pub fn render_icon(ui: &mut Ui, name: &str, size: f32, tint: Color32) -> Response {
    ui.label(icon_text(name, size, tint))
}

/// Paint a Phosphor Fill icon centered inside `rect`.
pub fn paint_icon(ui: &Ui, name: &str, rect: Rect, size: f32, tint: Color32) {
    ui.painter().text(
        rect.center(),
        Align2::CENTER_CENTER,
        glyph(name),
        FontId::proportional(size),
        tint,
    );
}

/// Render an inline icon alongside text in a button or label.
pub fn icon_text_ui(
    ui: &mut Ui,
    icon_name: &str,
    text: &str,
    size: f32,
    tint: Color32,
    text_color: Color32,
) -> Response {
    ui.horizontal(|ui| {
        render_icon(ui, icon_name, size, tint);
        ui.add_space(4.0);
        ui.colored_label(text_color, text)
    })
    .inner
}

/// Helper to create a compact square icon-only button.
pub fn icon_button(name: &str, size: f32, tint: Color32) -> egui::Button<'static> {
    egui::Button::new(icon_text(name, size, tint)).min_size(Vec2::splat(28.0))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_phosphor_icons_mapping() {
        for name in [
            "cpu",
            "bolt",
            "danger-circle",
            "check-circle",
            "chart-square",
            "tuning-square",
            "sliders",
            "compass",
            "clipboard-list",
            "code",
            "link",
            "document-text",
            "folder",
            "add-circle",
            "copy",
            "server",
            "shield-check",
            "play",
            "stop",
            "refresh",
            "settings",
            "sun",
            "moon",
            "github",
            "monitor",
            "skull",
            "robot",
        ] {
            assert!(!glyph(name).is_empty(), "empty glyph for {name}");
        }
    }
}
