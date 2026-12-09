//! DaisyUI `fantasy` (Light) and `forest` (Dark) Theme Engine for bareConfig.
//!
//! Provides semantic color tokens (`base_100`, `base_200`, `base_300`, `base_content`,
//! `primary`, `secondary`, `accent`, `neutral`, `info`, `success`, `warning`, `error`,
//! and `*_content` foregrounds) converted to native `egui::Visuals`.

use egui::{Color32, CornerRadius, Stroke, Visuals};

/// User theme preference: follows OS/browser system theme by default, or forces dark/light.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ThemePreference {
    #[default]
    System,
    Dark,
    Light,
}

impl ThemePreference {
    /// Cycle through `System -> Dark -> Light -> System`.
    pub fn cycle(&mut self) {
        *self = match self {
            Self::System => Self::Dark,
            Self::Dark => Self::Light,
            Self::Light => Self::System,
        };
    }

    /// Resolve to a concrete `ThemeMode` given whether the host OS/browser prefers dark mode.
    pub fn resolve(&self, system_is_dark: bool) -> ThemeMode {
        match self {
            Self::System => {
                if system_is_dark {
                    ThemeMode::ForestDark
                } else {
                    ThemeMode::FantasyLight
                }
            }
            Self::Dark => ThemeMode::ForestDark,
            Self::Light => ThemeMode::FantasyLight,
        }
    }

    /// Icon name for the current preference.
    pub fn icon_name(&self) -> &'static str {
        match self {
            Self::System => "monitor",
            Self::Dark => "moon",
            Self::Light => "sun",
        }
    }

    /// Tooltip label for the current preference.
    pub fn tooltip(&self) -> &'static str {
        match self {
            Self::System => "Theme: System (click to switch to Dark)",
            Self::Dark => "Theme: Dark Forest (click to switch to Light)",
            Self::Light => "Theme: Light Fantasy (click to switch to System)",
        }
    }
}

/// Theme modes supported by bareConfig Workbench.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ThemeMode {
    FantasyLight,
    #[default]
    ForestDark,
}

impl ThemeMode {
    /// Toggle between `FantasyLight` and `ForestDark`.
    pub fn toggle(&mut self) {
        *self = match self {
            Self::FantasyLight => Self::ForestDark,
            Self::ForestDark => Self::FantasyLight,
        };
    }

    /// Whether the current mode is dark.
    pub fn is_dark(&self) -> bool {
        matches!(self, Self::ForestDark)
    }

    /// Human-readable name of the theme.
    pub fn name(&self) -> &'static str {
        match self {
            Self::FantasyLight => "Fantasy",
            Self::ForestDark => "Forest",
        }
    }

    // =========================================================================
    // DAISYUI SEMANTIC TOKENS
    // =========================================================================

    /// `base-100`: main canvas background.
    pub fn base_100(&self) -> Color32 {
        match self {
            Self::FantasyLight => Color32::from_rgb(255, 255, 255), // #FFFFFF
            Self::ForestDark => Color32::from_rgb(23, 18, 18),      // #171212
        }
    }

    /// `base-200`: elevated cards, panels, and sidebars.
    pub fn base_200(&self) -> Color32 {
        match self {
            Self::FantasyLight => Color32::from_rgb(242, 242, 242), // #F2F2F2
            Self::ForestDark => Color32::from_rgb(30, 24, 24),      // #1E1818
        }
    }

    /// `base-300`: subtle borders, dividers, and secondary recessed surfaces.
    pub fn base_300(&self) -> Color32 {
        match self {
            Self::FantasyLight => Color32::from_rgb(229, 230, 230), // #E5E6E6
            Self::ForestDark => Color32::from_rgb(43, 35, 35),      // #2B2323
        }
    }

    /// `base-content`: primary high-contrast foreground text.
    pub fn base_content(&self) -> Color32 {
        match self {
            Self::FantasyLight => Color32::from_rgb(31, 41, 55),   // #1F2937
            Self::ForestDark => Color32::from_rgb(203, 201, 201),  // #CBC9C9
        }
    }

    /// `primary`: primary action / active tab accent.
    pub fn primary(&self) -> Color32 {
        match self {
            Self::FantasyLight => Color32::from_rgb(110, 11, 117), // #6E0B75
            Self::ForestDark => Color32::from_rgb(30, 184, 84),    // #1EB854
        }
    }

    /// `primary-content`: legible foreground text/icon on `primary`.
    pub fn primary_content(&self) -> Color32 {
        match self {
            Self::FantasyLight => Color32::from_rgb(255, 255, 255), // #FFFFFF
            Self::ForestDark => Color32::from_rgb(9, 42, 20),       // #092A14
        }
    }

    /// `secondary`: secondary accent (used for BareFOC highlights).
    pub fn secondary(&self) -> Color32 {
        match self {
            Self::FantasyLight => Color32::from_rgb(0, 126, 189),  // #007EBD
            Self::ForestDark => Color32::from_rgb(29, 184, 142),   // #1DB88E
        }
    }

    /// `secondary-content`: legible foreground on `secondary`.
    pub fn secondary_content(&self) -> Color32 {
        match self {
            Self::FantasyLight => Color32::from_rgb(255, 255, 255),
            Self::ForestDark => Color32::from_rgb(6, 40, 31),
        }
    }

    /// `accent`: tertiary accent (used for BareBOOT / warm highlights).
    pub fn accent(&self) -> Color32 {
        match self {
            Self::FantasyLight => Color32::from_rgb(248, 134, 13), // #F8860D
            Self::ForestDark => Color32::from_rgb(29, 184, 171),   // #1DB8AB
        }
    }

    /// `accent-content`: legible foreground on `accent`.
    pub fn accent_content(&self) -> Color32 {
        match self {
            Self::FantasyLight => Color32::from_rgb(255, 255, 255),
            Self::ForestDark => Color32::from_rgb(5, 38, 35),
        }
    }

    /// `neutral`: neutral container/pill background.
    pub fn neutral(&self) -> Color32 {
        match self {
            Self::FantasyLight => Color32::from_rgb(31, 41, 55),   // #1F2937
            Self::ForestDark => Color32::from_rgb(25, 54, 45),     // #19362D
        }
    }

    /// `neutral-content`: legible foreground on `neutral`.
    pub fn neutral_content(&self) -> Color32 {
        match self {
            Self::FantasyLight => Color32::from_rgb(255, 255, 255),
            Self::ForestDark => Color32::from_rgb(229, 236, 234),
        }
    }

    /// `info`: informational accent (high-contrast on `base_100` / `base_200`).
    pub fn info(&self) -> Color32 {
        match self {
            Self::FantasyLight => Color32::from_rgb(0, 126, 189),  // #007EBD
            Self::ForestDark => Color32::from_rgb(58, 191, 248),   // #3ABFF8
        }
    }

    /// `success`: positive/connected/valid status color.
    pub fn success(&self) -> Color32 {
        match self {
            Self::FantasyLight => Color32::from_rgb(22, 163, 74),  // #16A34A
            Self::ForestDark => Color32::from_rgb(54, 211, 153),   // #36D399
        }
    }

    /// `warning`: caution/pending status color.
    pub fn warning(&self) -> Color32 {
        match self {
            Self::FantasyLight => Color32::from_rgb(217, 119, 6),  // #D97706
            Self::ForestDark => Color32::from_rgb(251, 189, 35),   // #FBBD23
        }
    }

    /// `error`: fault/estop/error status color.
    pub fn error(&self) -> Color32 {
        match self {
            Self::FantasyLight => Color32::from_rgb(220, 38, 38),  // #DC2626
            Self::ForestDark => Color32::from_rgb(248, 114, 114),  // #F87272
        }
    }

    /// Legible foreground text/icon on `error`.
    pub fn error_content(&self) -> Color32 {
        match self {
            Self::FantasyLight => Color32::from_rgb(255, 255, 255),
            Self::ForestDark => Color32::from_rgb(60, 10, 10),
        }
    }

    // =========================================================================
    // SEMANTIC CONVENIENCE ALIASES
    // =========================================================================

    pub fn bg_base(&self) -> Color32 {
        self.base_100()
    }

    pub fn bg_surface(&self) -> Color32 {
        self.base_200()
    }

    pub fn bg_surface_secondary(&self) -> Color32 {
        self.base_300()
    }

    pub fn border(&self) -> Color32 {
        self.base_300()
    }

    pub fn text_primary(&self) -> Color32 {
        self.base_content()
    }

    pub fn text_muted(&self) -> Color32 {
        match self {
            Self::FantasyLight => Color32::from_rgb(100, 110, 125),
            Self::ForestDark => Color32::from_rgb(142, 138, 138),
        }
    }

    pub fn accent_barefoc(&self) -> Color32 {
        self.secondary()
    }

    pub fn accent_bareboot(&self) -> Color32 {
        self.accent()
    }

    pub fn icon_tint_primary(&self) -> Color32 {
        self.base_content()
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
            Self::FantasyLight => {
                let mut v = Visuals::light();
                v.panel_fill = self.base_100();
                v.window_fill = self.base_200();
                v.extreme_bg_color = self.base_100();
                v.override_text_color = Some(self.base_content());

                v.widgets.noninteractive.bg_fill = self.base_200();
                v.widgets.noninteractive.corner_radius = CornerRadius::same(8);
                v.widgets.noninteractive.bg_stroke = Stroke::new(1.0, self.base_300());
                v.widgets.noninteractive.fg_stroke = Stroke::new(1.0, self.base_content());

                v.widgets.inactive.bg_fill = self.base_200();
                v.widgets.inactive.corner_radius = CornerRadius::same(8);
                v.widgets.inactive.bg_stroke = Stroke::new(1.0, self.base_300());
                v.widgets.inactive.fg_stroke = Stroke::new(1.0, self.base_content());

                v.widgets.hovered.bg_fill = self.base_300();
                v.widgets.hovered.corner_radius = CornerRadius::same(8);
                v.widgets.hovered.bg_stroke = Stroke::new(1.0, self.primary());
                v.widgets.hovered.fg_stroke = Stroke::new(1.0, self.base_content());

                v.widgets.active.bg_fill = self.primary();
                v.widgets.active.corner_radius = CornerRadius::same(8);
                v.widgets.active.bg_stroke = Stroke::new(1.0, self.primary());
                v.widgets.active.fg_stroke = Stroke::new(1.0, self.primary_content());

                v.widgets.open.bg_fill = self.base_200();
                v.widgets.open.corner_radius = CornerRadius::same(8);
                v.widgets.open.bg_stroke = Stroke::new(1.0, self.base_300());

                v.selection.bg_fill = Color32::from_rgba_unmultiplied(110, 11, 117, 38);
                v.selection.stroke = Stroke::new(1.0, self.primary());
                v
            }
            Self::ForestDark => {
                let mut v = Visuals::dark();
                v.panel_fill = self.base_100();
                v.window_fill = self.base_200();
                v.extreme_bg_color = self.base_100();
                v.override_text_color = Some(self.base_content());

                v.widgets.noninteractive.bg_fill = self.base_200();
                v.widgets.noninteractive.corner_radius = CornerRadius::same(8);
                v.widgets.noninteractive.bg_stroke = Stroke::new(1.0, self.base_300());
                v.widgets.noninteractive.fg_stroke = Stroke::new(1.0, self.base_content());

                v.widgets.inactive.bg_fill = self.base_200();
                v.widgets.inactive.corner_radius = CornerRadius::same(8);
                v.widgets.inactive.bg_stroke = Stroke::new(1.0, self.base_300());
                v.widgets.inactive.fg_stroke = Stroke::new(1.0, self.base_content());

                v.widgets.hovered.bg_fill = self.base_300();
                v.widgets.hovered.corner_radius = CornerRadius::same(8);
                v.widgets.hovered.bg_stroke = Stroke::new(1.0, self.primary());
                v.widgets.hovered.fg_stroke = Stroke::new(1.0, self.base_content());

                v.widgets.active.bg_fill = self.primary();
                v.widgets.active.corner_radius = CornerRadius::same(8);
                v.widgets.active.bg_stroke = Stroke::new(1.0, self.primary());
                v.widgets.active.fg_stroke = Stroke::new(1.0, self.primary_content());

                v.widgets.open.bg_fill = self.base_200();
                v.widgets.open.corner_radius = CornerRadius::same(8);
                v.widgets.open.bg_stroke = Stroke::new(1.0, self.base_300());

                v.selection.bg_fill = Color32::from_rgba_unmultiplied(30, 184, 84, 52);
                v.selection.stroke = Stroke::new(1.0, self.primary());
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
        assert_eq!(theme, ThemeMode::ForestDark);
        assert!(theme.is_dark());
        assert_eq!(theme.name(), "Forest");

        theme.toggle();
        assert_eq!(theme, ThemeMode::FantasyLight);
        assert!(!theme.is_dark());
        assert_eq!(theme.name(), "Fantasy");

        theme.toggle();
        assert_eq!(theme, ThemeMode::ForestDark);
        assert!(theme.is_dark());
    }

    #[test]
    fn test_fantasy_palette_tokens() {
        let theme = ThemeMode::FantasyLight;
        assert_eq!(theme.base_100(), Color32::from_rgb(255, 255, 255));
        assert_eq!(theme.base_200(), Color32::from_rgb(242, 242, 242));
        assert_eq!(theme.base_300(), Color32::from_rgb(229, 230, 230));
        assert_eq!(theme.base_content(), Color32::from_rgb(31, 41, 55));
        assert_eq!(theme.primary(), Color32::from_rgb(110, 11, 117));
        assert_eq!(theme.secondary(), Color32::from_rgb(0, 126, 189));
        assert_eq!(theme.accent(), Color32::from_rgb(248, 134, 13));
    }

    #[test]
    fn test_forest_palette_tokens() {
        let theme = ThemeMode::ForestDark;
        assert_eq!(theme.base_100(), Color32::from_rgb(23, 18, 18));
        assert_eq!(theme.base_200(), Color32::from_rgb(30, 24, 24));
        assert_eq!(theme.base_300(), Color32::from_rgb(43, 35, 35));
        assert_eq!(theme.base_content(), Color32::from_rgb(203, 201, 201));
        assert_eq!(theme.primary(), Color32::from_rgb(30, 184, 84));
        assert_eq!(theme.secondary(), Color32::from_rgb(29, 184, 142));
        assert_eq!(theme.accent(), Color32::from_rgb(29, 184, 171));
    }

    #[test]
    fn test_visuals_generation() {
        let fantasy = ThemeMode::FantasyLight.visuals();
        assert_eq!(fantasy.panel_fill, Color32::from_rgb(255, 255, 255));
        assert_eq!(fantasy.override_text_color, Some(Color32::from_rgb(31, 41, 55)));

        let forest = ThemeMode::ForestDark.visuals();
        assert_eq!(forest.panel_fill, Color32::from_rgb(23, 18, 18));
        assert_eq!(forest.override_text_color, Some(Color32::from_rgb(203, 201, 201)));
    }

    #[test]
    fn test_theme_preference_cycle_and_resolve() {
        let mut pref = ThemePreference::default();
        assert_eq!(pref, ThemePreference::System);
        assert_eq!(pref.resolve(true), ThemeMode::ForestDark);
        assert_eq!(pref.resolve(false), ThemeMode::FantasyLight);
        assert_eq!(pref.icon_name(), "monitor");

        pref.cycle();
        assert_eq!(pref, ThemePreference::Dark);
        assert_eq!(pref.resolve(false), ThemeMode::ForestDark);
        assert_eq!(pref.icon_name(), "moon");

        pref.cycle();
        assert_eq!(pref, ThemePreference::Light);
        assert_eq!(pref.resolve(true), ThemeMode::FantasyLight);
        assert_eq!(pref.icon_name(), "sun");

        pref.cycle();
        assert_eq!(pref, ThemePreference::System);
    }
}
