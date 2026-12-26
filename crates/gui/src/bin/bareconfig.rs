#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

//! Native bareConfig workbench entry point.

#[cfg(not(target_arch = "wasm32"))]
fn main() -> eframe::Result<()> {
    // Headless MCP stdio mode: `bareconfig --mcp`.
    if std::env::args().any(|arg| arg == "--mcp") {
        let session = bareconfig_core::services::WorkbenchSession::new(
            bareconfig_core::services::SessionConfig::default(),
        );
        if let Err(e) = bareconfig_mcp::stdio::run_stdio(session) {
            eprintln!("Error in bareconfig MCP stdio server: {e}");
            std::process::exit(1);
        }
        std::process::exit(0);
    }

    let native_options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1120.0, 740.0])
            .with_min_inner_size([480.0, 560.0])
            .with_title("bareConfig Workbench"),
        ..Default::default()
    };

    eframe::run_native(
        "bareConfig Workbench",
        native_options,
        Box::new(|cc| {
            // Register egui_extras loaders
            bareconfig_gui::icons::install_loaders(&cc.egui_ctx);
            Ok(Box::new(bareconfig_gui::BareconfigApp::default()))
        }),
    )
}

#[cfg(target_arch = "wasm32")]
fn main() {}
