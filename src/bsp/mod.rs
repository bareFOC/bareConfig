//! Board Support Package (BSP) schema, discovery, code generation, and bootloader synthesis.

pub mod codegen;
pub mod discovery;
pub mod schema;
pub mod synthesis;
pub mod timer_solver;

pub use codegen::{generate_bsp_rust_code, generate_memory_x, process_board_build, BUILD_RS_TEMPLATE};
pub use discovery::BspDiscovery;
pub use schema::{
    parse_bareboot_toml, parse_barefoc_toml, serialize_bareboot_toml, serialize_barefoc_toml,
    BarebootTomlConfig, BarefocBoardConfig,
};
