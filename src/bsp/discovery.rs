//! Dynamic BSP discovery loader for `bareFOC/examples/` and GitHub runtime sync.
//!
//! Tier 1: Workspace Examples (`bareFOC/examples/*/barefoc.toml` when present on disk)
//! Tier 2: Custom search directories & User OS Config Directory (`~/.config/bareconfig/boards/`)
//! Runtime Remote: Live fetch from `https://api.github.com/repos/bareFOC/bareFOC/contents/examples`
//! and `https://raw.githubusercontent.com/bareFOC/bareFOC/main/examples/<name>/barefoc.toml`
//! (used automatically on WASM or standalone native installs without a local checkout).

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::mpsc::Sender;

use crate::bsp::schema::{parse_barefoc_toml, BarefocBoardConfig};

pub const GITHUB_EXAMPLES_API: &str =
    "https://api.github.com/repos/bareFOC/bareFOC/contents/examples";
pub const GITHUB_EXAMPLES_RAW_BASE: &str =
    "https://raw.githubusercontent.com/bareFOC/bareFOC/main/examples";

#[derive(Debug, Clone)]
pub struct DiscoveredBoard {
    pub config: BarefocBoardConfig,
    pub path: Option<PathBuf>,
    pub raw_toml: Option<String>,
}

pub struct BspDiscovery {
    custom_search_dirs: Vec<PathBuf>,
}

impl Default for BspDiscovery {
    fn default() -> Self {
        Self::new()
    }
}

impl BspDiscovery {
    pub fn new() -> Self {
        Self {
            custom_search_dirs: Vec::new(),
        }
    }

    pub fn with_custom_dir(mut self, dir: PathBuf) -> Self {
        self.custom_search_dirs.push(dir);
        self
    }

    /// Load boards from `bareFOC/examples/*/barefoc.toml` with their on-disk paths.
    pub fn load_examples(&self) -> Vec<DiscoveredBoard> {
        let mut boards = Vec::new();
        #[cfg(not(target_arch = "wasm32"))]
        {
            let candidates = [
                PathBuf::from("bareFOC/examples"),
                PathBuf::from("../bareFOC/examples"),
                PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../bareFOC/examples"),
            ];
            for dir in candidates {
                if dir.is_dir() {
                    Self::scan_directory_with_paths(&dir, &mut boards);
                    if !boards.is_empty() {
                        break;
                    }
                }
            }
        }
        boards
    }

    /// Load boards from custom search directories (primarily used in tests).
    pub fn load_custom_dirs_with_paths(&self) -> Vec<DiscoveredBoard> {
        let mut boards = Vec::new();
        #[cfg(not(target_arch = "wasm32"))]
        for dir in &self.custom_search_dirs {
            if dir.is_dir() {
                Self::scan_directory_with_paths(dir, &mut boards);
            }
        }
        boards
    }

    /// Load boards from User OS config directory (`~/.config/bareconfig/boards/`).
    pub fn load_user_config_with_paths(&self) -> Vec<DiscoveredBoard> {
        let mut boards = Vec::new();
        #[cfg(not(target_arch = "wasm32"))]
        if let Some(config_dir) = dirs::config_dir() {
            let os_boards_dir = config_dir.join("bareconfig").join("boards");
            if os_boards_dir.is_dir() {
                Self::scan_directory_with_paths(&os_boards_dir, &mut boards);
            }
        }
        boards
    }

    /// Discover all local boards across workspace examples, custom dirs, and user config.
    pub fn discover_with_paths(&self) -> Vec<DiscoveredBoard> {
        let mut board_map: HashMap<String, DiscoveredBoard> = HashMap::new();

        for entry in self.load_examples() {
            board_map.insert(entry.config.board.name.clone(), entry);
        }

        for entry in self.load_custom_dirs_with_paths() {
            board_map.insert(entry.config.board.name.clone(), entry);
        }

        for entry in self.load_user_config_with_paths() {
            board_map.insert(entry.config.board.name.clone(), entry);
        }

        let mut result: Vec<DiscoveredBoard> = board_map.into_values().collect();
        result.sort_by(|a, b| a.config.board.name.cmp(&b.config.board.name));
        result
    }

    /// Discover all local boards, returning just their parsed `BarefocBoardConfig`.
    pub fn discover_all(&self) -> Vec<BarefocBoardConfig> {
        self.discover_with_paths()
            .into_iter()
            .map(|d| d.config)
            .collect()
    }

    pub fn find_board(&self, name: &str) -> Option<BarefocBoardConfig> {
        self.discover_all().into_iter().find(|b| b.board.name == name)
    }

    #[cfg(not(target_arch = "wasm32"))]
    fn scan_directory_with_paths(dir: &Path, out: &mut Vec<DiscoveredBoard>) {
        let entries = match std::fs::read_dir(dir) {
            Ok(e) => e,
            Err(_) => return,
        };

        for entry in entries.flatten() {
            let path = entry.path();
            if path.is_file() && path.file_name().and_then(|s| s.to_str()) == Some("barefoc.toml") {
                if let Ok(text) = std::fs::read_to_string(&path) {
                    if let Ok(board) = parse_barefoc_toml(&text) {
                        out.push(DiscoveredBoard {
                            config: board,
                            path: Some(path),
                            raw_toml: Some(text),
                        });
                    }
                }
            } else if path.is_dir() {
                let candidate = path.join("barefoc.toml");
                if candidate.is_file() {
                    if let Ok(text) = std::fs::read_to_string(&candidate) {
                        if let Ok(board) = parse_barefoc_toml(&text) {
                            out.push(DiscoveredBoard {
                                config: board,
                                path: Some(candidate),
                                raw_toml: Some(text),
                            });
                        }
                    }
                }
            }
        }
    }
}

/// Parses the GitHub Contents API JSON array for `examples/` and returns directory names.
pub fn parse_github_examples_dir_listing(json_str: &str) -> Result<Vec<String>, String> {
    let entries: Vec<serde_json::Value> =
        serde_json::from_str(json_str).map_err(|e| format!("Invalid GitHub API JSON: {e}"))?;
    let mut dirs = Vec::new();
    for entry in entries {
        if entry.get("type").and_then(|v| v.as_str()) == Some("dir") {
            if let Some(name) = entry.get("name").and_then(|v| v.as_str()) {
                dirs.push(name.to_string());
            }
        }
    }
    Ok(dirs)
}

/// Spawns an asynchronous background fetch of `bareFOC/bareFOC/examples/*/barefoc.toml`
/// from GitHub and sends the discovered boards over `tx`.
pub fn spawn_github_examples_fetch(tx: Sender<Result<Vec<DiscoveredBoard>, String>>) {
    #[cfg(target_arch = "wasm32")]
    {
        wasm_bindgen_futures::spawn_local(async move {
            let result = fetch_github_examples_wasm().await;
            let _ = tx.send(result);
        });
    }

    #[cfg(not(target_arch = "wasm32"))]
    {
        std::thread::spawn(move || {
            let result = fetch_github_examples_native();
            let _ = tx.send(result);
        });
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn fetch_url_native(url: &str) -> Result<String, String> {
    let output = std::process::Command::new("curl")
        .args(["-fsSL", "-H", "User-Agent: bareconfig", url])
        .output()
        .map_err(|e| format!("Failed to invoke curl for {url}: {e}"))?;
    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        return Err(format!("HTTP fetch failed for {url}: {}", stderr.trim()));
    }
    String::from_utf8(output.stdout).map_err(|e| format!("Invalid UTF-8 from {url}: {e}"))
}

#[cfg(not(target_arch = "wasm32"))]
fn fetch_github_examples_native() -> Result<Vec<DiscoveredBoard>, String> {
    let listing_json = fetch_url_native(GITHUB_EXAMPLES_API)?;
    let dirs = parse_github_examples_dir_listing(&listing_json)?;
    let mut boards = Vec::new();
    for dir_name in dirs {
        let raw_url = format!("{GITHUB_EXAMPLES_RAW_BASE}/{dir_name}/barefoc.toml");
        if let Ok(toml_text) = fetch_url_native(&raw_url) {
            if let Ok(config) = parse_barefoc_toml(&toml_text) {
                boards.push(DiscoveredBoard {
                    config,
                    path: Some(PathBuf::from(format!("bareFOC/examples/{dir_name}/barefoc.toml"))),
                    raw_toml: Some(toml_text),
                });
            }
        }
    }
    boards.sort_by(|a, b| a.config.board.name.cmp(&b.config.board.name));
    Ok(boards)
}

#[cfg(target_arch = "wasm32")]
async fn fetch_url_wasm(url: &str) -> Result<String, String> {
    use wasm_bindgen::JsCast;
    use wasm_bindgen_futures::JsFuture;

    let opts = web_sys::RequestInit::new();
    opts.set_method("GET");
    opts.set_mode(web_sys::RequestMode::Cors);

    let request = web_sys::Request::new_with_str_and_init(url, &opts)
        .map_err(|e| format!("Request::new failed: {e:?}"))?;
    request
        .headers()
        .set("Accept", "application/vnd.github.v3+json")
        .map_err(|e| format!("Headers::set failed: {e:?}"))?;

    let window = web_sys::window().ok_or_else(|| "No browser window".to_string())?;
    let resp_val = JsFuture::from(window.fetch_with_request(&request))
        .await
        .map_err(|e| format!("Fetch failed for {url}: {e:?}"))?;
    let resp: web_sys::Response = resp_val
        .dyn_into()
        .map_err(|_| "Response cast failed".to_string())?;
    if !resp.ok() {
        return Err(format!("HTTP {} for {url}", resp.status()));
    }
    let text_promise = resp.text().map_err(|e| format!("Response::text failed: {e:?}"))?;
    let text_val = JsFuture::from(text_promise)
        .await
        .map_err(|e| format!("Response text await failed: {e:?}"))?;
    text_val
        .as_string()
        .ok_or_else(|| "Response text is not a string".to_string())
}

#[cfg(target_arch = "wasm32")]
async fn fetch_github_examples_wasm() -> Result<Vec<DiscoveredBoard>, String> {
    let listing_json = fetch_url_wasm(GITHUB_EXAMPLES_API).await?;
    let dirs = parse_github_examples_dir_listing(&listing_json)?;
    let mut boards = Vec::new();
    for dir_name in dirs {
        let raw_url = format!("{GITHUB_EXAMPLES_RAW_BASE}/{dir_name}/barefoc.toml");
        if let Ok(toml_text) = fetch_url_wasm(&raw_url).await {
            if let Ok(config) = parse_barefoc_toml(&toml_text) {
                boards.push(DiscoveredBoard {
                    config,
                    path: None,
                    raw_toml: Some(toml_text),
                });
            }
        }
    }
    boards.sort_by(|a, b| a.config.board.name.cmp(&b.config.board.name));
    Ok(boards)
}

/// Triggers a browser file download on WASM targets.
#[cfg(target_arch = "wasm32")]
pub fn trigger_browser_download(filename: &str, content: &str) -> Result<(), String> {
    use wasm_bindgen::JsCast;

    let window = web_sys::window().ok_or_else(|| "No browser window".to_string())?;
    let document = window.document().ok_or_else(|| "No document".to_string())?;

    let parts = js_sys::Array::new();
    parts.push(&wasm_bindgen::JsValue::from_str(content));
    let bag = web_sys::BlobPropertyBag::new();
    bag.set_type("text/plain;charset=utf-8");
    let blob = web_sys::Blob::new_with_str_sequence_and_options(&parts, &bag)
        .map_err(|e| format!("Blob::new failed: {e:?}"))?;
    let url = web_sys::Url::create_object_url_with_blob(&blob)
        .map_err(|e| format!("create_object_url failed: {e:?}"))?;

    let elem = document
        .create_element("a")
        .map_err(|e| format!("create_element failed: {e:?}"))?;
    let anchor: web_sys::HtmlAnchorElement = elem
        .dyn_into()
        .map_err(|_| "HtmlAnchorElement cast failed".to_string())?;
    anchor.set_href(&url);
    anchor.set_download(filename);
    if let Some(body) = document.body() {
        let _ = body.append_child(&anchor);
        anchor.click();
        let _ = body.remove_child(&anchor);
    } else {
        anchor.click();
    }
    let _ = web_sys::Url::revoke_object_url(&url);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    const TEST_MINIATA_TOML: &str = r#"
[board]
name = "miniata-stm32h5"
description = "Miniata Ultra-Compact Integrated FOC Actuator (STM32H503KB)"
mcu = "stm32h503kbu6"

[communication.uart1]
bootloader = true
tx_pin = "PB6"
rx_pin = "PB7"
bitrate = 250000

[safety]
max_voltage_v = 12.6
max_current_a = 5.0
max_velocity_rad_s = 200.0

[defaults]
node_id = 1
pole_pairs = 7
voltage_limit = 6.0
current_limit = 2.0
velocity_limit = 100.0

[gate_driver]
type = "drv8311"
topology = "half_bridge"
pwm_pin = ["PB5", "PA9", "PA8"]
en_pin = ["PB1", "PB0", "PA7"]
sleep_pin = "PB15"
fault_pin = "^!PB12"

[sensor.motor]
type = "mt6701_ssi"
bus = "SPI2"
clk_pin = "PA12"
data_pin = "PA15"
cs_pin = "!PA11"
"#;

    #[test]
    fn test_custom_dir_override() {
        let temp_dir = std::env::temp_dir().join("bareconfig_test_custom_dir");
        let _ = fs::remove_dir_all(&temp_dir);
        let board_dir = temp_dir.join("miniata-stm32h5");
        fs::create_dir_all(&board_dir).unwrap();

        let overridden_toml = TEST_MINIATA_TOML.replace(
            "Miniata Ultra-Compact Integrated FOC Actuator (STM32H503KB)",
            "Overridden Local Board Description",
        );
        fs::write(board_dir.join("barefoc.toml"), overridden_toml).unwrap();

        let discovery = BspDiscovery::new().with_custom_dir(temp_dir.clone());
        let discovered = discovery.discover_all();
        let miniata = discovered.iter().find(|b| b.board.name == "miniata-stm32h5").unwrap();
        assert_eq!(miniata.board.description, "Overridden Local Board Description");

        let _ = fs::remove_dir_all(&temp_dir);
    }

    #[test]
    fn test_examples_discovery_includes_workspace_boards() {
        let discovery = BspDiscovery::new();
        let examples = discovery.load_examples();
        assert!(
            examples.len() >= 3,
            "Expected at least 3 example boards (fishyservo, microspora, miniata), got {}",
            examples.len()
        );
        for entry in &examples {
            assert!(
                entry.path.as_ref().is_some_and(|p| p.is_file()),
                "Example board {} should have a valid on-disk barefoc.toml path",
                entry.config.board.name
            );
            assert!(entry.raw_toml.is_some());
        }
        let with_paths = discovery.discover_with_paths();
        assert!(with_paths.iter().any(|b| b.config.board.name.contains("miniata")));
        assert!(with_paths.iter().any(|b| b.config.board.name.contains("fishy")));
        assert!(with_paths.iter().any(|b| b.config.board.name.contains("microspora")));
    }

    #[test]
    fn test_parse_github_examples_listing() {
        let sample = r#"[
            {"name": "fishyservo", "type": "dir"},
            {"name": "microspora", "type": "dir"},
            {"name": "miniata", "type": "dir"},
            {"name": "README.md", "type": "file"}
        ]"#;
        let dirs = parse_github_examples_dir_listing(sample).unwrap();
        assert_eq!(dirs, vec!["fishyservo", "microspora", "miniata"]);
    }
}
