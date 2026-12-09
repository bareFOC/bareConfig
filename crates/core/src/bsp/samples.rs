//! Embedded sample configurations shared by every bareConfig frontend.

/// Example Miniata `barefoc.cfg`, embedded at compile time.
///
/// Kept in the core crate so the GUI editor and the MCP tools serve the same
/// bytes without either frontend depending on the other.
pub const DEFAULT_MINIATA_SAMPLE: &str =
    include_str!("../../../../../bareFOC/examples/miniata/barefoc.cfg");
