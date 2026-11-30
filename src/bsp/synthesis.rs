//! Bootloader configuration synthesis from `barefoc.cfg`.
//!
//! Automatically extracts and synthesizes matching BareBoot / Katapult profile
//! parameters directly from the declarative BareFOC BSP specification.

use bareboot_client::BarebootConfig;
use crate::bsp::schema::{BarebootCfgConfig, BarefocBoardConfig, RawMemoryLayout};

impl BarefocBoardConfig {
    /// Synthesizes a `bareboot_client::BarebootConfig` directly from the board's `barefoc.cfg`.
    pub fn to_bareboot_config(&self) -> BarebootConfig {
        let transport = self
            .primary_host_port()
            .map(|(_, p)| p.protocol.clone())
            .unwrap_or_else(|| "uart".to_string());
        BarebootConfig {
            target: if !self.board.mcu.is_empty() {
                self.board.mcu.clone()
            } else {
                self.board.family.clone()
            },
            transport,
            boot_window_ms: self.bootloader.boot_window_ms,
        }
    }

    /// Synthesizes a full `BarebootCfgConfig` representing the unified `bareboot.cfg` structure.
    pub fn to_bareboot_cfg_config(&self) -> BarebootCfgConfig {
        let mut board = self.board.clone();
        board.initial_pins = self
            .resolved_initial_pins()
            .into_iter()
            .map(|r| r.spec)
            .collect();
        BarebootCfgConfig {
            board,
            memory: RawMemoryLayout {
                flash_origin: Some(self.memory.flash_origin),
                flash_size: Some(self.memory.flash_size),
                ram_origin: Some(self.memory.ram_origin),
                ram_size: Some(self.memory.ram_size),
                bootloader_origin: self.memory.bootloader_origin,
                bootloader_size: self.memory.bootloader_size,
                app_origin: Some(self.memory.app_origin),
                app_size: Some(self.memory.app_size),
                nvm_origin: self.memory.nvm_origin,
                nvm_size: self.memory.nvm_size,
                page_size: self.memory.page_size,
            },
            communication: self.communication.clone(),
            bootloader: self.bootloader.clone(),
        }
    }

    /// Serializes the synthesized bootloader profile directly to a `bareboot.cfg` string.
    pub fn to_bareboot_cfg_string(&self) -> Result<String, String> {
        let config = self.to_bareboot_cfg_config();
        crate::bsp::schema::serialize_bareboot_cfg(&config)
    }
}

#[cfg(test)]
mod tests {
    use crate::bsp::schema::parse_barefoc_cfg;

    const MINIATA_EXAMPLE_CFG: &str =
        include_str!("../../../bareFOC/examples/miniata/barefoc.cfg");

    #[test]
    fn test_synthesis_miniata() {
        let board = parse_barefoc_cfg(MINIATA_EXAMPLE_CFG).expect("Valid miniata cfg");

        let client_cfg = board.to_bareboot_config();
        assert_eq!(client_cfg.target, "stm32h503kbu6");
        assert_eq!(client_cfg.transport, "uart");
        assert_eq!(client_cfg.boot_window_ms, 250);

        let boot_cfg = board.to_bareboot_cfg_config();
        assert_eq!(boot_cfg.board.family, "stm32h5");
        assert_eq!(boot_cfg.board.mcu, "stm32h503kbu6");
        assert_eq!(boot_cfg.memory.flash_size, Some(131072));
        assert_eq!(boot_cfg.memory.ram_size, Some(32768));
        assert_eq!(boot_cfg.memory.app_origin, Some(0x08002000));
        assert_eq!(boot_cfg.communication["uart1"].bitrate, Some(250000));
        assert!(boot_cfg
            .board
            .initial_pins
            .iter()
            .any(|p| p.to_klipper_string() == "!PB15"));

        let cfg_str = board.to_bareboot_cfg_string().expect("Synthesize cfg string");
        assert!(cfg_str.contains("family: stm32h5"));
        assert!(cfg_str.contains("[communication uart1]"));
        assert!(cfg_str.contains("initial_pins:"));
    }
}
