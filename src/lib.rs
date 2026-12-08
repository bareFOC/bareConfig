pub mod app;
pub mod bsp;
pub mod engine;
pub mod home;
pub mod icons;
#[cfg(not(target_arch = "wasm32"))]
pub mod mcp;
pub mod setup;
pub mod studio;
pub mod theme;
pub mod ui_kit;

pub use app::{AppMode, BareconfigApp};
pub use home::{HomeAction, HomeState};
#[cfg(not(target_arch = "wasm32"))]
pub use mcp::McpServer;
pub use setup::{SetupPage, SetupState};
pub use theme::ThemeMode;

pub fn version() -> &'static str {
    env!("CARGO_PKG_VERSION")
}
