# bareConfig

Cross-platform graphical workbench, MCP server and flashing CLI for BareFOC motor controllers and BareBoot bootloaders.

## Features

- **Beginner & Advanced Modes**: Guided 5-step zero-to-spin setup by default, with full Studio tools (Oscilloscope, Cascaded Loop Diagram, Vector Scope, 512-byte Control Table Hex Inspector, Bus Sniffer) in Advanced mode.
- **Dynamic Board Presets**: Discovers board configurations from `bareFOC/examples/*/barefoc.cfg` and `./boards/*/barefoc.cfg` with `parse_barefoc_cfg` validation.
- **On-Disk Config Editor**: Open, edit, validate, and save Klipper-style `barefoc.cfg` and `bareboot.cfg` files.
- **Hardware & Programmer Transports**: USB Serial (UART), Linux I2C/I3C, SocketCAN, `probe-rs` SWD, and offline Simulation.
- **Built-in MCP Server**: Stdio (`bareconfig-mcp` or `bareconfig --mcp`) and HTTP/SSE (`127.0.0.1:8765`) for AI-assisted motor commissioning.

## Workspace layout

```
bareConfig/
├── crates/
│   ├── core/     bareconfig-core  engine (transports, worker, bridge, registers) + bsp
│   ├── mcp/      bareconfig-mcp   MCP protocol, stdio + HTTP/SSE server, tools
│   └── gui/      bareconfig-gui   egui workbench (native `bareconfig` binary)
├── apps/
│   └── cli/      bareboot-cli     firmware flashing CLI
└── web/          bareconfig-web   wasm entry + Trunk/Node packaging
```

## Build & run

```bash
# Native workbench
cargo run -p bareconfig-gui --bin bareconfig          # or ./launch.sh

# Headless MCP server (stdio)
cargo run -p bareconfig-mcp

# Firmware CLI
cargo run -p bareboot-cli -- --firmware app.bin --passthrough serial:///dev/ttyACM0

# Web / WebAssembly
cd web && trunk serve
```

## WebAssembly (GitHub Pages)

```bash
cd web
trunk serve --release
```

The Pages workflow (`.github/workflows/pages.yml`) builds `web/` and publishes `web/dist`.
