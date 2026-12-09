//! Shared Workspace UI Kit for bareConfig Workbench.
//!
//! Enforces one unified design language across every non-Home workspace screen:
//! - Single-elevation cards (`base_200`, 1px `base_300` hairline, 8px radius, 16px padding)
//! - Consistent Workspace Page Header with top-right Primary & Secondary actions
//! - Standardized button hierarchy (Primary, Secondary, Accent, Ghost, Danger, Tab)
//! - Uniform 12px-gutter responsive 2-column splits & inline status feedback

use egui::{Align, Color32, CornerRadius, Frame, Layout, Margin, Response, RichText, Stroke, Ui, Vec2};

use crate::icons;
use crate::theme::ThemeMode;

pub const CARD_RADIUS: u8 = 8;
pub const BTN_RADIUS: u8 = 6;
pub const CARD_PAD: i8 = 16;
pub const COL_GAP: f32 = 12.0;
pub const TWO_COL_BREAKPOINT: f32 = 840.0;
pub const BTN_H_STD: f32 = 32.0;
pub const BTN_H_COMPACT: f32 = 28.0;

/// Primary call-to-action button (filled `theme.primary()`, 32px height, single-line).
pub fn primary_button(ui: &mut Ui, theme: &ThemeMode, label: &str, enabled: bool) -> Response {
    let fg = if enabled {
        theme.primary_content()
    } else {
        theme.text_muted()
    };
    let fill = if enabled {
        theme.primary()
    } else {
        theme.base_300()
    };
    let stroke = if enabled {
        theme.primary()
    } else {
        theme.base_300()
    };
    let btn = egui::Button::new(RichText::new(label).size(12.5).strong().color(fg))
        .fill(fill)
        .stroke(Stroke::new(1.0, stroke))
        .corner_radius(CornerRadius::same(BTN_RADIUS))
        .min_size(Vec2::new(0.0, BTN_H_STD));
    ui.add_enabled(enabled, btn)
}

/// Secondary neutral outlined button (32px height, `base_100` fill, `base_300` border).
pub fn secondary_button(ui: &mut Ui, theme: &ThemeMode, label: &str, enabled: bool) -> Response {
    let fg = if enabled {
        theme.base_content()
    } else {
        theme.text_muted()
    };
    let btn = egui::Button::new(RichText::new(label).size(12.0).strong().color(fg))
        .fill(theme.base_100())
        .stroke(Stroke::new(1.0, theme.base_300()))
        .corner_radius(CornerRadius::same(BTN_RADIUS))
        .min_size(Vec2::new(0.0, BTN_H_STD));
    ui.add_enabled(enabled, btn)
}

/// Accent-tinted secondary button (ideal for next-stage navigation e.g. `Drive & Scope ->`).
pub fn accent_button(ui: &mut Ui, theme: &ThemeMode, label: &str, enabled: bool) -> Response {
    let fg = if enabled {
        theme.accent_barefoc()
    } else {
        theme.text_muted()
    };
    let btn = egui::Button::new(RichText::new(label).size(12.0).strong().color(fg))
        .fill(theme.base_100())
        .stroke(Stroke::new(1.0, theme.base_300()))
        .corner_radius(CornerRadius::same(BTN_RADIUS))
        .min_size(Vec2::new(0.0, BTN_H_STD));
    ui.add_enabled(enabled, btn)
}

/// Compact inline button (28px height) for toolbars, filters, and card-level secondary actions.
pub fn compact_button(ui: &mut Ui, theme: &ThemeMode, label: &str, active: bool) -> Response {
    let fg = if active {
        theme.primary_content()
    } else {
        theme.base_content()
    };
    let fill = if active {
        theme.primary()
    } else {
        theme.base_100()
    };
    let border = if active {
        theme.primary()
    } else {
        theme.base_300()
    };
    let btn = egui::Button::new(RichText::new(label).size(11.5).strong().color(fg))
        .fill(fill)
        .stroke(Stroke::new(1.0, border))
        .corner_radius(CornerRadius::same(BTN_RADIUS))
        .min_size(Vec2::new(0.0, BTN_H_COMPACT));
    ui.add(btn)
}

/// Danger / destructive outline button (32px height).
pub fn danger_button(ui: &mut Ui, theme: &ThemeMode, label: &str, enabled: bool) -> Response {
    let fg = if enabled {
        theme.error()
    } else {
        theme.text_muted()
    };
    let btn = egui::Button::new(RichText::new(label).size(12.0).strong().color(fg))
        .fill(theme.base_100())
        .stroke(Stroke::new(1.0, theme.base_300()))
        .corner_radius(CornerRadius::same(BTN_RADIUS))
        .min_size(Vec2::new(0.0, BTN_H_STD));
    ui.add_enabled(enabled, btn)
}

/// Unified Workspace Page Header rendered at the top of every non-Home screen.
///
/// - Left zone: icon + 16pt title + 1-line subtitle + optional inline status feedback.
/// - Right zone: consistent top-right action slot (Primary CTA anchored far-right via RTL on wide viewports;
///   wraps cleanly below title on narrow viewports so nothing ever clips).
#[allow(clippy::too_many_arguments)]
pub fn workspace_header(
    ui: &mut Ui,
    theme: &ThemeMode,
    content_w: f32,
    icon_name: &str,
    title: &str,
    subtitle: &str,
    status: Option<(&str, Color32)>,
    mut actions_rtl: impl FnMut(&mut Ui),
) {
    let surface = theme.base_200();
    let border = theme.base_300();
    let text_main = theme.base_content();
    let text_muted = theme.text_muted();
    let inner_w = (content_w - 34.0).max(200.0);

    Frame::new()
        .fill(surface)
        .stroke(Stroke::new(1.0, border))
        .corner_radius(CornerRadius::same(CARD_RADIUS))
        .inner_margin(Margin::symmetric(16, 12))
        .show(ui, |ui| {
            ui.set_width(inner_w);
            ui.set_max_width(inner_w);

            if inner_w >= 680.0 {
                ui.horizontal(|ui| {
                    let title_max_w = (inner_w * 0.56).max(200.0);
                    ui.allocate_ui_with_layout(
                        Vec2::new(title_max_w, 0.0),
                        Layout::top_down(Align::LEFT),
                        |ui| {
                            ui.set_max_width(title_max_w);
                            ui.horizontal(|ui| {
                                icons::render_icon(ui, icon_name, 17.0, theme.primary());
                                ui.add_space(4.0);
                                ui.label(
                                    RichText::new(title)
                                        .size(16.0)
                                        .strong()
                                        .color(text_main),
                                );
                            });
                            if !subtitle.is_empty() {
                                ui.add_space(2.0);
                                ui.label(RichText::new(subtitle).size(12.0).color(text_muted));
                            }
                        },
                    );
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        ui.spacing_mut().item_spacing.x = 8.0;
                        actions_rtl(ui);
                    });
                });
            } else {
                ui.horizontal(|ui| {
                    icons::render_icon(ui, icon_name, 16.0, theme.primary());
                    ui.add_space(4.0);
                    ui.label(
                        RichText::new(title)
                            .size(15.5)
                            .strong()
                            .color(text_main),
                    );
                });
                if !subtitle.is_empty() {
                    ui.add_space(2.0);
                    ui.label(RichText::new(subtitle).size(11.5).color(text_muted));
                }
                ui.add_space(8.0);
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing.x = 8.0;
                    actions_rtl(ui);
                });
            }

            if let Some((msg, col)) = status {
                if !msg.is_empty() {
                    ui.add_space(6.0);
                    ui.label(RichText::new(msg).size(11.5).strong().color(col));
                }
            }
        });
}

/// Single-elevation standard section card (`base_200`, 1px `base_300` hairline, 8px radius, 16px pad).
pub fn section_card<R>(
    ui: &mut Ui,
    theme: &ThemeMode,
    outer_w: f32,
    add_contents: impl FnOnce(&mut Ui, f32) -> R,
) -> R {
    let inner_w = (outer_w - (CARD_PAD as f32 * 2.0 + 2.0)).max(160.0);
    Frame::new()
        .fill(theme.base_200())
        .stroke(Stroke::new(1.0, theme.base_300()))
        .corner_radius(CornerRadius::same(CARD_RADIUS))
        .inner_margin(Margin::same(CARD_PAD))
        .show(ui, |ui| {
            ui.set_width(inner_w);
            ui.set_max_width(inner_w);
            add_contents(ui, inner_w)
        })
        .inner
}

/// Standard section card with a uniform title row, optional subtitle, right-aligned header slot, and divider.
pub fn section_card_titled<R>(
    ui: &mut Ui,
    theme: &ThemeMode,
    outer_w: f32,
    title: &str,
    subtitle: &str,
    header_right: impl FnOnce(&mut Ui),
    body: impl FnOnce(&mut Ui, f32) -> R,
) -> R {
    let text_main = theme.base_content();
    let text_muted = theme.text_muted();
    section_card(ui, theme, outer_w, |ui, inner_w| {
        ui.horizontal(|ui| {
            ui.label(RichText::new(title).size(14.0).strong().color(text_main));
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                header_right(ui);
            });
        });
        if !subtitle.is_empty() {
            ui.add_space(2.0);
            ui.label(RichText::new(subtitle).size(11.5).color(text_muted));
        }
        ui.add_space(8.0);
        ui.separator();
        ui.add_space(10.0);
        body(ui, inner_w)
    })
}

/// Consistent responsive 2-column layout helper (splits side-by-side at >= 840px with 12px gutter, stacks below).
pub fn two_column_split(
    ui: &mut Ui,
    content_w: f32,
    left_ratio: f32,
    left_fn: impl FnOnce(&mut Ui, f32),
    right_fn: impl FnOnce(&mut Ui, f32),
) {
    let mut unit = ();
    two_column_split_with(
        ui,
        content_w,
        left_ratio,
        &mut unit,
        |_, ui, w| left_fn(ui, w),
        |_, ui, w| right_fn(ui, w),
    );
}

/// Responsive 2-column split that threads a shared mutable context sequentially into the left and right panes.
pub fn two_column_split_with<T>(
    ui: &mut Ui,
    content_w: f32,
    left_ratio: f32,
    ctx: &mut T,
    left_fn: impl FnOnce(&mut T, &mut Ui, f32),
    right_fn: impl FnOnce(&mut T, &mut Ui, f32),
) {
    if content_w >= TWO_COL_BREAKPOINT {
        let left_w = ((content_w - COL_GAP - 2.0) * left_ratio).floor().max(260.0);
        let right_w = (content_w - COL_GAP - 2.0 - left_w).floor().max(240.0);
        ui.horizontal_top(|ui| {
            ui.spacing_mut().item_spacing.x = COL_GAP;
            ui.allocate_ui_with_layout(
                Vec2::new(left_w, 0.0),
                Layout::top_down(Align::LEFT),
                |ui| {
                    ui.set_max_width(left_w);
                    left_fn(ctx, ui, left_w);
                },
            );
            ui.allocate_ui_with_layout(
                Vec2::new(right_w, 0.0),
                Layout::top_down(Align::LEFT),
                |ui| {
                    ui.set_max_width(right_w);
                    right_fn(ctx, ui, right_w);
                },
            );
        });
    } else {
        left_fn(ctx, ui, content_w);
        ui.add_space(COL_GAP);
        right_fn(ctx, ui, content_w);
    }
}
