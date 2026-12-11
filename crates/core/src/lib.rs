//! # bareconfig-core
//!
//! Shared transport, worker and board-support layer for the bareConfig
//! frontends. Owns the hardware/transport engine (`engine`) and the board
//! discovery / `barefoc.cfg` parsing layer (`bsp`), so the GUI, MCP server and
//! any future frontend drive the same code.

pub mod bsp;
pub mod engine;
pub mod safety;
pub mod services;
