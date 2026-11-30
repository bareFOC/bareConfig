# bareConfig

Cross-platform graphical workbench and MCP server for BareFOC motor controllers and BareBoot bootloaders.

## Features

- **Beginner & Advanced Modes**: Guided 5-step zero-to-spin setup by default, with full Studio tools (Oscilloscope, Cascaded Loop Diagram, Vector Scope, 512-byte Control Table Hex Inspector, Bus Sniffer) in Advanced mode.
- **Dynamic Board Presets**: Discovers board configurations from `bareFOC/examples/*/barefoc.cfg` and `./boards/*/barefoc.cfg` with `parse_barefoc_cfg` validation.
- **On-Disk Config Editor**: Open, edit, validate, and save Klipper-style `barefoc.cfg` and `bareboot.cfg` files.
- **Hardware & Programmer Transports**: USB Serial (UART), Linux I2C/I3C, SocketCAN, `probe-rs` SWD, and offline Simulation.
- **Built-in MCP Server**: Stdio (`bareconfig --mcp`) and HTTP/SSE (`127.0.0.1:8765`) for AI-assisted motor commissioning.

## WebAssembly (GitHub Pages)

```bash
trunk serve --release
```
