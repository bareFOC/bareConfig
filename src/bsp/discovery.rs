//! 4-tier BSP discovery loader:
//! Tier 1: Embedded Registry (compiled-in official boards)
//! Tier 2: Workspace Examples (`bareFOC/examples/*/barefoc.toml`)
//! Tier 3: Local Project Boards (`./boards/*/barefoc.toml`)
//! Tier 4: User OS Config Directory (`~/.config/bareconfig/boards/`)

use std::collections::HashMap;
use std::path::{Path, PathBuf};

use crate::bsp::schema::{parse_barefoc_toml, BarefocBoardConfig};

pub const EMBEDDED_MINIATA_TOML: &str = include_str!("../../boards/miniata-stm32h5/barefoc.toml");

#[derive(Debug, Clone)]
pub struct DiscoveredBoard {
    pub config: BarefocBoardConfig,
    pub path: Option<PathBuf>,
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

    /// Load boards from Tier 1 (Embedded registry)
    pub fn load_tier1_embedded(&self) -> Vec<BarefocBoardConfig> {
        let mut boards = Vec::new();
        if let Ok(board) = parse_barefoc_toml(EMBEDDED_MINIATA_TOML) {
            boards.push(board);
        }
        boards
    }

    /// Load boards from `bareFOC/examples/*/barefoc.toml` with their on-disk paths.
    pub fn load_examples(&self) -> Vec<DiscoveredBoard> {
        let mut boards = Vec::new();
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
        boards
    }

    /// Load boards from Tier 2 (`./boards/*/barefoc.toml`)
    pub fn load_tier2_local(&self) -> Vec<BarefocBoardConfig> {
        self.load_tier2_local_with_paths()
            .into_iter()
            .map(|d| d.config)
            .collect()
    }

    /// Load boards from Tier 2 (`./boards/*/barefoc.toml`) and custom dirs with paths.
    pub fn load_tier2_local_with_paths(&self) -> Vec<DiscoveredBoard> {
        let mut boards = Vec::new();
        let local_dir = Path::new("boards");
        if local_dir.is_dir() {
            Self::scan_directory_with_paths(local_dir, &mut boards);
        }
        for dir in &self.custom_search_dirs {
            if dir.is_dir() {
                Self::scan_directory_with_paths(dir, &mut boards);
            }
        }
        boards
    }

    /// Load boards from Tier 3 (OS config directory)
    pub fn load_tier3_user_config(&self) -> Vec<BarefocBoardConfig> {
        self.load_tier3_user_config_with_paths()
            .into_iter()
            .map(|d| d.config)
            .collect()
    }

    /// Load boards from Tier 3 (OS config directory) with paths.
    pub fn load_tier3_user_config_with_paths(&self) -> Vec<DiscoveredBoard> {
        let mut boards = Vec::new();
        if let Some(config_dir) = dirs::config_dir() {
            let os_boards_dir = config_dir.join("bareconfig").join("boards");
            if os_boards_dir.is_dir() {
                Self::scan_directory_with_paths(&os_boards_dir, &mut boards);
            }
        }
        boards
    }

    /// Discover all boards across all tiers, returning `DiscoveredBoard { config, path }`.
    /// Higher tiers override lower tiers by `board.name`.
    pub fn discover_with_paths(&self) -> Vec<DiscoveredBoard> {
        let mut board_map: HashMap<String, DiscoveredBoard> = HashMap::new();

        // Tier 1: Embedded defaults
        for board in self.load_tier1_embedded() {
            board_map.insert(
                board.board.name.clone(),
                DiscoveredBoard {
                    config: board,
                    path: None,
                },
            );
        }

        // Tier 2: Workspace bareFOC/examples/*/barefoc.toml
        for entry in self.load_examples() {
            board_map.insert(entry.config.board.name.clone(), entry);
        }

        // Tier 3: Local project boards (overrides examples & embedded)
        for entry in self.load_tier2_local_with_paths() {
            board_map.insert(entry.config.board.name.clone(), entry);
        }

        // Tier 4: User OS config boards (overrides all)
        for entry in self.load_tier3_user_config_with_paths() {
            board_map.insert(entry.config.board.name.clone(), entry);
        }

        let mut result: Vec<DiscoveredBoard> = board_map.into_values().collect();
        result.sort_by(|a, b| a.config.board.name.cmp(&b.config.board.name));
        result
    }

    /// Discover all boards across all tiers, with higher tiers overriding lower tiers.
    pub fn discover_all(&self) -> Vec<BarefocBoardConfig> {
        self.discover_with_paths()
            .into_iter()
            .map(|d| d.config)
            .collect()
    }

    pub fn find_board(&self, name: &str) -> Option<BarefocBoardConfig> {
        self.discover_all().into_iter().find(|b| b.board.name == name)
    }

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
                            });
                        }
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    #[test]
    fn test_embedded_tier1_discovery() {
        let discovery = BspDiscovery::new();
        let boards = discovery.load_tier1_embedded();
        assert!(!boards.is_empty(), "Embedded tier1 should contain at least one board");
        let miniata = boards.iter().find(|b| b.board.name == "miniata-stm32h5");
        assert!(miniata.is_some(), "miniata-stm32h5 must be in embedded tier1");
    }

    #[test]
    fn test_tier2_override() {
        let temp_dir = std::env::temp_dir().join("bareconfig_test_tier2");
        let _ = fs::remove_dir_all(&temp_dir);
        let board_dir = temp_dir.join("miniata-stm32h5");
        fs::create_dir_all(&board_dir).unwrap();

        // Create an overriding version of miniata-stm32h5 with modified description
        let overridden_toml = EMBEDDED_MINIATA_TOML.replace(
            "Miniata Ultra-Compact Integrated FOC Actuator (STM32H503KB)",
            "Overridden Local Board Description"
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
        }
        let with_paths = discovery.discover_with_paths();
        assert!(with_paths.iter().any(|b| b.config.board.name.contains("miniata")));
        assert!(with_paths.iter().any(|b| b.config.board.name.contains("fishy")));
        assert!(with_paths.iter().any(|b| b.config.board.name.contains("microspora")));
    }
}
