//! Headless MCP stdio server (`bareconfig-mcp`).
//!
//! Equivalent to `bareconfig --mcp`, but links only `bareconfig-mcp` and
//! `bareconfig-core` (no egui/eframe).

fn main() {
    if let Err(e) = bareconfig_mcp::run_stdio_server() {
        eprintln!("Error in bareconfig MCP stdio server: {e}");
        std::process::exit(1);
    }
}
