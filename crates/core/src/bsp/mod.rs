//! Board Support Package (BSP) schema, discovery, code generation, and bootloader synthesis.

pub mod discovery;
pub mod driver_pool;

pub use bare_bsp::{
    codegen, schema, synthesis, timer_solver,
    generate_bsp_rust_code, generate_memory_x, process_board_build, BUILD_RS_TEMPLATE,
    parse_bareboot_cfg, parse_barefoc_cfg, serialize_bareboot_cfg, serialize_barefoc_cfg,
    BarebootCfgConfig, BarefocBoardConfig, ResolvedSafePin, SafePinSource,
};
pub use discovery::BspDiscovery;
pub use driver_pool::{
    motor_type_short_name, DriverResourcePool, DriverStageResource, MotorHardwareAllocation,
    MAX_LOGICAL_MOTORS,
};

/// Extension trait bridging `bare_bsp::BarefocBoardConfig` to `bareboot_client::BarebootConfig`.
pub trait BarefocBoardConfigExt {
    fn to_bareboot_config(&self) -> bareboot_client::BarebootConfig;
}

impl BarefocBoardConfigExt for BarefocBoardConfig {
    fn to_bareboot_config(&self) -> bareboot_client::BarebootConfig {
        let transport = self
            .primary_host_port()
            .map(|(_, p)| p.protocol.clone())
            .unwrap_or_else(|| "uart".to_string());
        bareboot_client::BarebootConfig {
            target: if !self.board.mcu.is_empty() {
                self.board.mcu.clone()
            } else {
                self.board.family.clone()
            },
            transport,
            boot_window_ms: self.bootloader.boot_window_ms,
        }
    }
}

pub mod samples;
