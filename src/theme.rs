//! Modern Theme Engine for bareConfig Workbench.
//!
//! Provides high-contrast DaisyUI-inspired `lofi` (Light Mode) and OLED `black` (Dark Mode)
//! palettes converted to native `egui::Visuals`.

use egui::{Color32, CornerRadius, Stroke, Visuals};

/// Theme modes supported by bareConfig Workbench.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ThemeMode {
    LofiLight,
    #[default]
    BlackDark,
}

impl ThemeMode {
    /// Toggle between light and dark themes.
    pub fn toggle(&mut self) {
        *self = match self {
            Self::LofiLight => Self::BlackDark,
            Self::BlackDark => Self::LofiLight,
        };
    }

    /// Whether the current mode is dark.
    pub fn is_dark(&self) -> bool {
        matches!(self, Self::BlackDark)
    }

    /// Human-readable name of the theme.
    pub fn name(&self) -> &'static str {
        match self {
            Self::LofiLight => "Lofi Light",
            Self::BlackDark => "Black Dark",
        }
    }

    // =========================================================================
    // PALETTE TOKENS
    // =========================================================================

    /// Base 100 canvas fill.
    /// Lofi: pure white (#FFFFFF). Black: true pitch black (#000000).
    pub fn bg_base(&self) -> Color32 {
        match self {
            Self::LofiLight => Color32::from_rgb(255, 255, 255), // #FFFFFF
            Self::BlackDark => Color32::from_rgb(0, 0, 0),       // #000000
        }
    }

    /// Base 200 elevated card and surface fill.
    /// Lofi: #F7F7F7. Black: #1E1E1E.
    pub fn bg_surface(&self) -> Color32 {
        match self {
            Self::LofiLight => Color32::from_rgb(247, 247, 247), // #F7F7F7
            Self::BlackDark => Color32::from_rgb(30, 30, 30),    // #1E1E1E
        }
    }

    /// Base 200 secondary elevated card fill.
    pub fn bg_surface_secondary(&self) -> Color32 {
        match self {
            Self::LofiLight => Color32::from_rgb(239, 239, 239), // #EFEFEF
            Self::BlackDark => Color32::from_rgb(38, 38, 38),    // #262626
        }
    }

    /// Base 300 1px border stroke color.
    /// Lofi: #F0F0F0. Black: #242424.
    pub fn border(&self) -> Color32 {
        match self {
            Self::LofiLight => Color32::from_rgb(240, 240, 240), // #F0F0F0
            Self::BlackDark => Color32::from_rgb(36, 36, 36),    // #242424
        }
    }

    /// High contrast text color.
    /// Lofi: pure black (#000000). Black: light gray (#DEDEDE).
    pub fn text_primary(&self) -> Color32 {
        match self {
            Self::LofiLight => Color32::from_rgb(0, 0, 0),       // #000000
            Self::BlackDark => Color32::from_rgb(222, 222, 222), // #DEDEDE
        }
    }

    /// Secondary muted text color.
    pub fn text_muted(&self) -> Color32 {
        match self {
            Self::LofiLight => Color32::from_rgb(115, 115, 115), // #737373
            Self::BlackDark => Color32::from_rgb(136, 136, 136), // #888888
        }
    }

    /// Primary accent color.
    /// Lofi: #292929. Black: #4D4D4D.
    pub fn primary(&self) -> Color32 {
        match self {
            Self::LofiLight => Color32::from_rgb(41, 41, 41),    // #292929
            Self::BlackDark => Color32::from_rgb(77, 77, 77),    // #4D4D4D
        }
    }

    /// Info accent color.
    /// Lofi: #5FCFDD. Black: #38BDF8.
    pub fn info(&self) -> Color32 {
        match self {
            Self::LofiLight => Color32::from_rgb(95, 207, 221),  // #5FCFDD
            Self::BlackDark => Color32::from_rgb(56, 189, 248),  // #38BDF8
        }
    }

    /// Success status accent color.
    /// Lofi: #69FEC3. Black: #028002 / #22C55E.
    pub fn success(&self) -> Color32 {
        match self {
            Self::LofiLight => Color32::from_rgb(105, 254, 195), // #69FEC3
            Self::BlackDark => Color32::from_rgb(34, 197, 94),   // #22C55E
        }
    }

    /// Warning status accent color.
    /// Lofi: #FFCE69. Black: #FBBF24.
    pub fn warning(&self) -> Color32 {
        match self {
            Self::LofiLight => Color32::from_rgb(255, 206, 105), // #FFCE69
            Self::BlackDark => Color32::from_rgb(251, 191, 36),  // #FBBF24
        }
    }

    /// Error status accent color.
    /// Lofi: #FF9181. Black: #FF0301 / #EF4444.
    pub fn error(&self) -> Color32 {
        match self {
            Self::LofiLight => Color32::from_rgb(255, 145, 129), // #FF9181
            Self::BlackDark => Color32::from_rgb(239, 68, 68),   // #EF4444
        }
    }

    /// BareFOC accent (Info token).
    pub fn accent_barefoc(&self) -> Color32 {
        self.info()
    }

    /// BareBoot accent (Warning token).
    pub fn accent_bareboot(&self) -> Color32 {
        self.warning()
    }

    pub fn icon_tint_primary(&self) -> Color32 {
        self.text_primary()
    }

    pub fn icon_tint_muted(&self) -> Color32 {
        self.text_muted()
    }

    pub fn icon_tint_barefoc(&self) -> Color32 {
        self.accent_barefoc()
    }

    pub fn icon_tint_bareboot(&self) -> Color32 {
        self.accent_bareboot()
    }

    pub fn icon_tint_danger(&self) -> Color32 {
        self.error()
    }

    pub fn icon_tint_success(&self) -> Color32 {
        self.success()
    }

    /// Build and return the configured `egui::Visuals` for this theme.
    pub fn visuals(&self) -> Visuals {
        match self {
            Self::LofiLight => {
                let mut v = Visuals::light();
                v.panel_fill = self.bg_base();
                v.window_fill = self.bg_surface();
                v.extreme_bg_color = Color32::from_rgb(250, 250, 250);
                v.override_text_color = Some(self.text_primary());

                // Non-interactive widgets (e.g. card frames, headers)
                v.widgets.noninteractive.bg_fill = self.bg_surface();
                v.widgets.noninteractive.corner_radius = CornerRadius::same(6);
                v.widgets.noninteractive.bg_stroke = Stroke::new(1.0, self.border());
                v.widgets.noninteractive.fg_stroke = Stroke::new(1.0, self.text_primary());

                // Inactive clickable widgets
                v.widgets.inactive.bg_fill = Color32::from_rgb(243, 244, 246);
                v.widgets.inactive.corner_radius = CornerRadius::same(6);
                v.widgets.inactive.bg_stroke = Stroke::new(1.0, self.border());
                v.widgets.inactive.fg_stroke = Stroke::new(1.0, self.text_primary());

                // Hovered widgets
                v.widgets.hovered.bg_fill = Color32::from_rgb(229, 231, 235);
                v.widgets.hovered.corner_radius = CornerRadius::same(6);
                v.widgets.hovered.bg_stroke = Stroke::new(1.0, Color32::from_rgb(156, 163, 175));
                v.widgets.hovered.fg_stroke = Stroke::new(1.0, self.text_primary());

                // Active pressed widgets
                v.widgets.active.bg_fill = Color32::from_rgb(209, 213, 219);
                v.widgets.active.corner_radius = CornerRadius::same(6);
                v.widgets.active.bg_stroke = Stroke::new(1.0, self.text_primary());
                v.widgets.active.fg_stroke = Stroke::new(1.0, self.text_primary());

                // Open menus / dropdowns
                v.widgets.open.bg_fill = Color32::from_rgb(243, 244, 246);
                v.widgets.open.corner_radius = CornerRadius::same(6);
                v.widgets.open.bg_stroke = Stroke::new(1.0, self.border());

                // Selection highlight
                v.selection.bg_fill = Color32::from_rgb(219, 234, 254);
                v.selection.stroke = Stroke::new(1.0, self.info());

                v
            }
            Self::BlackDark => {
                let mut v = Visuals::dark();
                v.panel_fill = self.bg_base(); // #000000 true pitch black
                v.window_fill = self.bg_surface(); // #141414
                v.extreme_bg_color = Color32::from_rgb(0, 0, 0);
                v.override_text_color = Some(self.text_primary());

                // Non-interactive widgets
                v.widgets.noninteractive.bg_fill = self.bg_surface();
                v.widgets.noninteractive.corner_radius = CornerRadius::same(6);
                v.widgets.noninteractive.bg_stroke = Stroke::new(1.0, self.border());
                v.widgets.noninteractive.fg_stroke = Stroke::new(1.0, self.text_primary());

                // Inactive clickable widgets
                v.widgets.inactive.bg_fill = Color32::from_rgb(26, 26, 26);
                v.widgets.inactive.corner_radius = CornerRadius::same(6);
                v.widgets.inactive.bg_stroke = Stroke::new(1.0, self.border());
                v.widgets.inactive.fg_stroke = Stroke::new(1.0, self.text_primary());

                // Hovered widgets
                v.widgets.hovered.bg_fill = Color32::from_rgb(38, 38, 38);
                v.widgets.hovered.corner_radius = CornerRadius::same(6);
                v.widgets.hovered.bg_stroke = Stroke::new(1.0, Color32::from_rgb(115, 115, 115));
                v.widgets.hovered.fg_stroke = Stroke::new(1.0, Color32::WHITE);

                // Active pressed widgets
                v.widgets.active.bg_fill = Color32::from_rgb(50, 50, 50);
                v.widgets.active.corner_radius = CornerRadius::same(6);
                v.widgets.active.bg_stroke = Stroke::new(1.0, Color32::WHITE);
                v.widgets.active.fg_stroke = Stroke::new(1.0, Color32::WHITE);

                // Open menus / dropdowns
                v.widgets.open.bg_fill = Color32::from_rgb(26, 26, 26);
                v.widgets.open.corner_radius = CornerRadius::same(6);
                v.widgets.open.bg_stroke = Stroke::new(1.0, self.border());

                // Selection highlight
                v.selection.bg_fill = Color32::from_rgb(14, 116, 144);
                v.selection.stroke = Stroke::new(1.0, self.info());

                v
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_theme_defaults_and_toggle() {
        let mut theme = ThemeMode::default();
        assert_eq!(theme, ThemeMode::BlackDark);
        assert!(theme.is_dark());
        assert_eq!(theme.name(), "Black Dark");

        theme.toggle();
        assert_eq!(theme, ThemeMode::LofiLight);
        assert!(!theme.is_dark());
        assert_eq!(theme.name(), "Lofi Light");

        theme.toggle();
        assert_eq!(theme, ThemeMode::BlackDark);
        assert!(theme.is_dark());
    }

    #[test]
    fn test_lofi_palette_tokens() {
        let theme = ThemeMode::LofiLight;
        assert_eq!(theme.bg_base(), Color32::from_rgb(255, 255, 255));
        assert_eq!(theme.bg_surface(), Color32::from_rgb(247, 247, 247));
        assert_eq!(theme.border(), Color32::from_rgb(240, 240, 240));
        assert_eq!(theme.text_primary(), Color32::from_rgb(0, 0, 0));
        assert_eq!(theme.primary(), Color32::from_rgb(41, 41, 41));
        assert_eq!(theme.info(), Color32::from_rgb(95, 207, 221));
        assert_eq!(theme.success(), Color32::from_rgb(105, 254, 195));
        assert_eq!(theme.warning(), Color32::from_rgb(255, 206, 105));
        assert_eq!(theme.error(), Color32::from_rgb(255, 145, 129));
    }

    #[test]
    fn test_black_palette_tokens() {
        let theme = ThemeMode::BlackDark;
        assert_eq!(theme.bg_base(), Color32::from_rgb(0, 0, 0));
        assert_eq!(theme.bg_surface(), Color32::from_rgb(30, 30, 30));
        assert_eq!(theme.border(), Color32::from_rgb(36, 36, 36));
        assert_eq!(theme.text_primary(), Color32::from_rgb(222, 222, 222));
        assert_eq!(theme.primary(), Color32::from_rgb(77, 77, 77));
        assert_eq!(theme.info(), Color32::from_rgb(56, 189, 248));
        assert_eq!(theme.success(), Color32::from_rgb(34, 197, 94));
        assert_eq!(theme.warning(), Color32::from_rgb(251, 191, 36));
        assert_eq!(theme.error(), Color32::from_rgb(239, 68, 68));
    }

    #[test]
    fn test_visuals_generation() {
        let lofi = ThemeMode::LofiLight.visuals();
        assert_eq!(lofi.panel_fill, Color32::from_rgb(255, 255, 255));
        assert_eq!(lofi.override_text_color, Some(Color32::from_rgb(0, 0, 0)));

        let black = ThemeMode::BlackDark.visuals();
        assert_eq!(black.panel_fill, Color32::from_rgb(0, 0, 0));
        assert_eq!(black.override_text_color, Some(Color32::from_rgb(222, 222, 222)));
    }
}
