//! Web (wasm32) bareConfig workbench entry point, built by Trunk from
//! `web/index.html` (`<link data-trunk rel="rust" data-bin="bareconfig-web" />`).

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
                    bareconfig_gui::icons::install_loaders(&cc.egui_ctx);
                    Ok(Box::new(bareconfig_gui::BareconfigApp::default()))
                }),
            )
            .await
            .expect("failed to start bareconfig web application");
    });
}

#[cfg(not(target_arch = "wasm32"))]
fn main() {}
