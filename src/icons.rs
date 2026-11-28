//! Solar Icons (BoldDuotone) Vector Catalog & Loader.
//!
//! Embeds resolution-independent Solar Icons in `BoldDuotone` style matching
//! DaisyUI `lofi` (Light) and `black` (Dark) monochromatic palettes with zero emojis.

use std::sync::OnceLock;
use craft_ui::icons::{SvgIconSet, SvgStyle};
use egui::{Color32, Image, ImageSource, Response, Ui, Vec2};

pub const ICONS: &[(&str, &[u8])] = &[
    ("cpu", include_bytes!("assets/icons/cpu.svg")),
    ("bolt", include_bytes!("assets/icons/bolt.svg")),
    ("danger-circle", include_bytes!("assets/icons/danger-circle.svg")),
    ("check-circle", include_bytes!("assets/icons/check-circle.svg")),
    ("chart-square", include_bytes!("assets/icons/chart-square.svg")),
    ("tuning-square", include_bytes!("assets/icons/tuning-square.svg")),
    ("compass", include_bytes!("assets/icons/compass.svg")),
    ("clipboard-list", include_bytes!("assets/icons/clipboard-list.svg")),
    ("code", include_bytes!("assets/icons/code.svg")),
    ("link", include_bytes!("assets/icons/link.svg")),
    ("document-text", include_bytes!("assets/icons/document-text.svg")),
    ("folder", include_bytes!("assets/icons/folder.svg")),
    ("add-circle", include_bytes!("assets/icons/add-circle.svg")),
    ("copy", include_bytes!("assets/icons/copy.svg")),
    ("server", include_bytes!("assets/icons/server.svg")),
    ("shield-check", include_bytes!("assets/icons/shield-check.svg")),
    ("play", include_bytes!("assets/icons/play.svg")),
    ("stop", include_bytes!("assets/icons/stop.svg")),
    ("refresh", include_bytes!("assets/icons/refresh.svg")),
    ("settings", include_bytes!("assets/icons/settings.svg")),
    ("sun", include_bytes!("assets/icons/sun.svg")),
    ("moon", include_bytes!("assets/icons/moon.svg")),
    ("github", include_bytes!("assets/icons/github.svg")),
    ("monitor", include_bytes!("assets/icons/monitor.svg")),
];

static ICON_SET: OnceLock<SvgIconSet> = OnceLock::new();

/// Returns the global static SvgIconSet.
pub fn icon_set() -> &'static SvgIconSet {
    ICON_SET.get_or_init(|| {
        let style = SvgStyle {
            current_color: "white",
            stroke_width: None,
        };
        SvgIconSet::new(ICONS, style, "bytes://bareconfig/icons/", "cpu")
    })
}

/// Retrieve the ImageSource for the named icon.
pub fn icon(name: &str) -> ImageSource<'static> {
    icon_set().source(name)
}

/// Register the egui_extras SVG loader on the given egui context.
pub fn install_loaders(ctx: &egui::Context) {
    egui_extras::install_image_loaders(ctx);
}

/// Render a standalone Solar Icon with custom size and tint.
pub fn render_icon(ui: &mut Ui, name: &str, size: f32, tint: Color32) -> Response {
    let img = Image::new(icon(name))
        .fit_to_exact_size(Vec2::splat(size))
        .tint(tint);
    ui.add(img)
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_solar_icons_catalog() {
        let set = icon_set();
        assert!(set.contains("cpu"));
        assert!(set.contains("bolt"));
        assert!(set.contains("danger-circle"));
        assert!(set.contains("check-circle"));
        assert!(set.contains("chart-square"));
        assert!(set.contains("tuning-square"));
        assert!(set.contains("compass"));
        assert!(set.contains("clipboard-list"));
        assert!(set.contains("code"));
        assert!(set.contains("link"));
        assert!(set.contains("document-text"));
        assert!(set.contains("folder"));
        assert!(set.contains("add-circle"));
        assert!(set.contains("copy"));
        assert!(set.contains("server"));
        assert!(set.contains("shield-check"));
        assert!(set.contains("play"));
        assert!(set.contains("stop"));
        assert!(set.contains("refresh"));
        assert!(set.contains("settings"));
        assert!(set.contains("sun"));
        assert!(set.contains("moon"));
    }

    #[test]
    fn test_canonical_and_source() {
        let set = icon_set();
        assert_eq!(set.canonical_name("cpu"), Some("cpu"));
        let src = icon("cpu");
        match src {
            ImageSource::Bytes { uri, .. } => {
                assert_eq!(uri.as_ref(), "bytes://bareconfig/icons/cpu.svg");
            }
            _ => panic!("Expected ImageSource::Bytes"),
        }
    }
}
