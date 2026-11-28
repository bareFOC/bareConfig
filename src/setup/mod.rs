//! Responsive Setup View for BareFOC and BareBoot.
//!
//! Adapts between a 200px left sidebar (>= 900px) and horizontal pill tabs (< 900px):
//! 1. Board & Pins (with `initial_safe_pins!` arbiter check)
//! 2. Host Comm Bus (UART, I2C, CAN, USB)
//! 3. BareBoot Flasher (Katapult Sector 0 with NVM preserve toggle)
//! 4. BareFOC Flasher (App Sector 1+ with NVM preserve toggle)
//! 5. TOML Editor

pub mod app_flasher;
pub mod board_pins;
pub mod bootloader_flasher;
pub mod host_comm;
pub mod toml_editor;

use egui::{CornerRadius, Frame, Margin, RichText, Stroke, Ui};
use crate::bsp::discovery::DiscoveredBoard;
use crate::bsp::schema::BarefocBoardConfig;
use crate::engine::worker::WorkerHandles;
use crate::icons;
use crate::theme::ThemeMode;

pub use app_flasher::AppFlasherState;
pub use bootloader_flasher::BootloaderFlasherState;
pub use host_comm::HostCommSettings;
pub use toml_editor::TomlEditorState;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SetupPage {
    #[default]
    BoardPins,
    HostComm,
    BareBootFlasher,
    BareFocFlasher,
    TomlConfig,
}

#[derive(Debug, Clone, Default)]
pub struct SetupState {
    pub active_page: SetupPage,
    pub host_comm: HostCommSettings,
    pub bootloader_flasher: BootloaderFlasherState,
    pub app_flasher: AppFlasherState,
    pub toml_editor: TomlEditorState,
    pub selected_bsp_name: String,
}

impl SetupState {
    pub fn render(
        &mut self,
        ui: &mut Ui,
        available_boards: &[BarefocBoardConfig],
        discovered_boards: &[DiscoveredBoard],
        worker: &WorkerHandles,
        theme: &ThemeMode,
        is_bareboot_mode: bool,
    ) {
        let bg_card = theme.base_200();
        let border_color = theme.base_300();
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();
        let accent_cyan = theme.accent_barefoc();
        let accent_amber = theme.accent_bareboot();

        let nav_items: &[(SetupPage, &str, &str)] = &[
            (SetupPage::BoardPins, "Board & Pins", "cpu"),
            (SetupPage::HostComm, "Host Comm Bus", "link"),
            (SetupPage::BareBootFlasher, "BareBoot Flasher", "bolt"),
            (SetupPage::BareFocFlasher, "BareFOC Flasher", "cpu"),
            (SetupPage::TomlConfig, "TOML Editor", "document-text"),
        ];

        let is_compact = ui.available_width() < 900.0;

        if is_compact {
            ui.vertical(|ui| {
                Frame::new()
                    .fill(bg_card)
                    .stroke(Stroke::new(1.0, border_color))
                    .corner_radius(CornerRadius::same(8))
                    .inner_margin(Margin::symmetric(8, 8))
                    .show(ui, |ui| {
                        ui.horizontal_wrapped(|ui| {
                            for (page, title, icon_name) in nav_items {
                                let is_active = self.active_page == *page;
                                let btn_fill = if is_active { theme.primary() } else { theme.base_100() };
                                let btn_text_color = if is_active { theme.primary_content() } else { text_main };
                                let icon_tint = if is_active { theme.primary_content() } else { text_muted };

                                let btn = egui::Button::new(
                                    RichText::new(*title).size(12.5).strong().color(btn_text_color),
                                )
                                .fill(btn_fill)
                                .stroke(Stroke::new(1.0, border_color))
                                .corner_radius(CornerRadius::same(6));

                                ui.horizontal(|ui| {
                                    icons::render_icon(ui, icon_name, 16.0, icon_tint);
                                    if ui.add_sized([124.0, 34.0], btn).clicked() {
                                        self.active_page = *page;
                                    }
                                });
                            }
                        });
                    });

                ui.add_space(8.0);
                self.render_active_page(ui, available_boards, discovered_boards, worker, theme);
            });
        } else {
            let full_h = ui.available_height();
            let sidebar_inner_h = (full_h - 26.0).max(200.0);
            ui.horizontal(|ui| {
                Frame::new()
                    .fill(bg_card)
                    .stroke(Stroke::new(1.0, border_color))
                    .corner_radius(CornerRadius::same(8))
                    .inner_margin(Margin::symmetric(8, 12))
                    .show(ui, |ui| {
                        ui.set_width(200.0);
                        ui.set_min_height(sidebar_inner_h);
                        ui.vertical(|ui| {
                            let header_title = if is_bareboot_mode { "BareBOOT Setup" } else { "BareFOC Setup" };
                            let header_color = if is_bareboot_mode { accent_amber } else { accent_cyan };
                            let header_icon = if is_bareboot_mode { "bolt" } else { "cpu" };

                            ui.horizontal(|ui| {
                                icons::render_icon(ui, header_icon, 18.0, header_color);
                                ui.add_space(4.0);
                                ui.label(RichText::new(header_title).size(14.0).strong().color(header_color));
                            });
                            ui.add_space(10.0);
                            ui.separator();
                            ui.add_space(8.0);

                            for (page, title, icon_name) in nav_items {
                                let is_active = self.active_page == *page;
                                let btn_fill = if is_active { theme.primary() } else { theme.base_200() };
                                let btn_text_color = if is_active { theme.primary_content() } else { text_main };
                                let icon_tint = if is_active { theme.primary_content() } else { text_muted };

                                let btn = egui::Button::new(
                                    RichText::new(format!("  {title}"))
                                        .size(13.0)
                                        .strong()
                                        .color(btn_text_color),
                                )
                                .fill(btn_fill)
                                .stroke(Stroke::new(1.0, if is_active { theme.primary() } else { border_color }))
                                .corner_radius(CornerRadius::same(6));

                                ui.horizontal(|ui| {
                                    icons::render_icon(ui, icon_name, 16.0, icon_tint);
                                    if ui.add_sized([164.0, 34.0], btn).clicked() {
                                        self.active_page = *page;
                                    }
                                });
                                ui.add_space(4.0);
                            }
                        });
                    });

                ui.add_space(10.0);
                self.render_active_page(ui, available_boards, discovered_boards, worker, theme);
            });
        }
    }

    fn render_active_page(
        &mut self,
        ui: &mut Ui,
        available_boards: &[BarefocBoardConfig],
        discovered_boards: &[DiscoveredBoard],
        worker: &WorkerHandles,
        theme: &ThemeMode,
    ) {
        let selected_board = available_boards.iter().find(|b| {
            b.board.name == self.selected_bsp_name || b.board.name.contains(&self.selected_bsp_name)
        });

        let avail_w = ui.available_width();
        let avail_h = ui.available_height();
        Frame::new()
            .fill(theme.base_100())
            .inner_margin(Margin::same(4))
            .show(ui, |ui| {
                ui.set_min_width((avail_w - 8.0).max(200.0));
                ui.set_min_height((avail_h - 8.0).max(200.0));
                match self.active_page {
                    SetupPage::BoardPins => {
                        board_pins::render_board_pins(ui, selected_board, theme);
                    }
                    SetupPage::HostComm => {
                        host_comm::render_host_comm(ui, &mut self.host_comm, theme);
                    }
                    SetupPage::BareBootFlasher => {
                        bootloader_flasher::render_bootloader_flasher(
                            &mut self.bootloader_flasher,
                            ui,
                            worker,
                            theme,
                        );
                    }
                    SetupPage::BareFocFlasher => {
                        app_flasher::render_app_flasher(
                            &mut self.app_flasher,
                            ui,
                            available_boards,
                            discovered_boards,
                            worker,
                            theme,
                        );
                    }
                    SetupPage::TomlConfig => {
                        toml_editor::render_toml_editor(
                            &mut self.toml_editor,
                            ui,
                            theme,
                            discovered_boards,
                        );
                    }
                }
            });
    }
}
