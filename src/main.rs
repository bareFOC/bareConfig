#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

#[cfg(not(target_arch = "wasm32"))]
fn main() -> eframe::Result<()> {
    // Check for CLI stdio MCP server flag
    if std::env::args().any(|arg| arg == "--mcp") {
        if let Err(e) = bareconfig::mcp::run_stdio_server() {
            eprintln!("Error in bareconfig MCP stdio server: {e}");
            std::process::exit(1);
        }
        std::process::exit(0);
    }

    let native_options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1280.0, 800.0])
            .with_min_inner_size([960.0, 600.0])
            .with_title("bareConfig Workbench"),
        ..Default::default()
    };

    eframe::run_native(
        "bareConfig Workbench",
        native_options,
        Box::new(|cc| {
            // Register egui_extras loaders
            bareconfig::icons::install_loaders(&cc.egui_ctx);
            Ok(Box::new(bareconfig::BareconfigApp::default()))
        }),
    )
}

#[cfg(target_arch = "wasm32")]
fn main() {
    use eframe::wasm_bindgen::JsCast as _;
    console_error_panic_hook::set_once();

    wasm_bindgen_futures::spawn_local(async {
        let document = web_sys::window().unwrap().document().unwrap();
        let canvas = document
            .get_element_by_id("bareconfig_canvas")
            .unwrap()
            .dyn_into::<web_sys::HtmlCanvasElement>()
            .unwrap();

        let web_options = eframe::WebOptions::default();
        eframe::WebRunner::new()
            .start(
                canvas,
                web_options,
                Box::new(|cc| {
                    bareconfig::icons::install_loaders(&cc.egui_ctx);
                    Ok(Box::new(bareconfig::BareconfigApp::default()))
                }),
            )
            .await
            .expect("failed to start bareconfig web application");
    });
}
