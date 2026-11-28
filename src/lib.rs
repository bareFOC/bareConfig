pub mod app;
pub mod bsp;
pub mod engine;
pub mod home;
pub mod icons;
pub mod mcp;
pub mod setup;
pub mod studio;
pub mod theme;

pub use app::{AppMode, BareconfigApp};
pub use home::{HomeAction, HomeState, WorkspaceMode};
pub use mcp::McpServer;
pub use setup::{SetupPage, SetupState};
pub use theme::ThemeMode;

pub fn version() -> &'static str {
    env!("CARGO_PKG_VERSION")
}
