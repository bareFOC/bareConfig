//! # bareconfig-gui
//!
//! egui workbench for BareFOC and BareBoot hardware (native desktop and web).
//! Frontend-agnostic transport and board discovery live in `bareconfig-core`;
//! the MCP server lives in `bareconfig-mcp`.

pub mod app;
pub mod home;
pub mod icons;
pub mod setup;
pub mod studio;
pub mod theme;
pub mod ui_kit;

pub use bareconfig_panels as panels;
pub use app::{AppMode, BareconfigApp};
pub use home::{HomeAction, HomeState};
pub use setup::{SetupPage, SetupState};
pub use theme::ThemeMode;

pub fn version() -> &'static str {
    env!("CARGO_PKG_VERSION")
}
