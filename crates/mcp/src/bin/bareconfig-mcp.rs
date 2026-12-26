//! Standalone headless `bareconfig-mcp` binary for AI agents and CI/CD pipelines.
//!
//! Zero GUI dependencies. Supports both `stdio` (default) and Streamable HTTP +
//! legacy SSE (`--transport http`), startup hardware auto-connect, board selection,
//! immutable safety ceilings, read-only mode, Bearer token auth, and JSONL audit logs.

use std::path::PathBuf;
use std::sync::Arc;
use std::thread;
use std::time::Duration;

use bareconfig_core::engine::worker::TransportConfig;
use bareconfig_core::safety::{SafetyCeilings, SafetyPolicy};
use bareconfig_core::services::{SessionConfig, WorkbenchSession};
use bareconfig_mcp::{stdio, McpServer, DEFAULT_MCP_PORT};

#[derive(Debug)]
struct CliArgs {
    transport: String,
    bind: String,
    port: u16,
    auth_token: Option<String>,
    connect: Option<String>,
    board: Option<String>,
    max_voltage: f32,
    max_current: f32,
    max_velocity: f32,
    lease_secs: u64,
    read_only: bool,
    audit_log: Option<PathBuf>,
}

impl Default for CliArgs {
    fn default() -> Self {
        Self {
            transport: "stdio".to_string(),
            bind: "127.0.0.1".to_string(),
            port: DEFAULT_MCP_PORT,
            auth_token: std::env::var("BARECONFIG_MCP_TOKEN").ok(),
            connect: None,
            board: None,
            max_voltage: 12.0,
            max_current: 5.0,
            max_velocity: 40.0,
            lease_secs: 15,
            read_only: false,
            audit_log: None,
        }
    }
}

fn print_usage() {
    eprintln!(
        "bareconfig-mcp — Autonomous headless MCP server for BareFOC & BareBoot\n\
         \n\
         USAGE:\n\
           bareconfig-mcp [OPTIONS]\n\
         \n\
         OPTIONS:\n\
           --transport <stdio|http>    MCP transport (default: stdio)\n\
           --bind <ADDR>               HTTP bind host (default: 127.0.0.1)\n\
           --port <PORT>               HTTP bind port (default: {DEFAULT_MCP_PORT})\n\
           --auth-token <TOKEN>        Bearer token (required for non-loopback bind; or env BARECONFIG_MCP_TOKEN)\n\
           --connect <SPEC>            Auto-connect on startup: sim | serial:/dev/ttyACM0[:115200] | multibus:/dev/ttyUSB0[:115200] | i2c:/dev/i2c-1[:0x20] | can:can0[:1000000]\n\
           --board <NAME>              Pre-load board .cfg (e.g. miniata)\n\
           --max-voltage <V>           Hard voltage ceiling & initial limit (default: 12.0)\n\
           --max-current <A>           Hard current ceiling & initial limit (default: 5.0)\n\
           --max-velocity <RAD/S>      Hard velocity ceiling & initial limit (default: 40.0)\n\
           --lease-secs <SECS>         Command-lease auto-disarm timeout (default: 15)\n\
           --read-only                 Lock server in read-only inspection mode\n\
           --audit-log <PATH>          Append JSONL safety & tool audit trail to file\n\
           -h, --help                  Show this help message"
    );
}

fn parse_args() -> Result<CliArgs, String> {
    let mut cfg = CliArgs::default();
    let mut args = std::env::args().skip(1);
    while let Some(flag) = args.next() {
        match flag.as_str() {
            "-h" | "--help" => {
                print_usage();
                std::process::exit(0);
            }
            "--transport" => {
                cfg.transport = args.next().ok_or("--transport requires a value")?;
            }
            "--bind" => {
                cfg.bind = args.next().ok_or("--bind requires a value")?;
            }
            "--port" => {
                let raw = args.next().ok_or("--port requires a value")?;
                cfg.port = raw.parse().map_err(|_| format!("Invalid --port '{raw}'"))?;
            }
            "--auth-token" => {
                cfg.auth_token = Some(args.next().ok_or("--auth-token requires a value")?);
            }
            "--connect" => {
                cfg.connect = Some(args.next().ok_or("--connect requires a value")?);
            }
            "--board" => {
                cfg.board = Some(args.next().ok_or("--board requires a value")?);
            }
            "--max-voltage" => {
                let raw = args.next().ok_or("--max-voltage requires a value")?;
                cfg.max_voltage = raw.parse().map_err(|_| format!("Invalid --max-voltage '{raw}'"))?;
            }
            "--max-current" => {
                let raw = args.next().ok_or("--max-current requires a value")?;
                cfg.max_current = raw.parse().map_err(|_| format!("Invalid --max-current '{raw}'"))?;
            }
            "--max-velocity" => {
                let raw = args.next().ok_or("--max-velocity requires a value")?;
                cfg.max_velocity = raw.parse().map_err(|_| format!("Invalid --max-velocity '{raw}'"))?;
            }
            "--lease-secs" => {
                let raw = args.next().ok_or("--lease-secs requires a value")?;
                cfg.lease_secs = raw.parse().map_err(|_| format!("Invalid --lease-secs '{raw}'"))?;
            }
            "--read-only" => {
                cfg.read_only = true;
            }
            "--audit-log" => {
                cfg.audit_log = Some(PathBuf::from(
                    args.next().ok_or("--audit-log requires a path")?,
                ));
            }
            other => {
                return Err(format!("Unknown argument '{other}'. Pass --help for usage."));
            }
        }
    }
    Ok(cfg)
}

fn parse_connect_spec(spec: &str) -> Result<TransportConfig, String> {
    let trimmed = spec.trim();
    if trimmed.eq_ignore_ascii_case("sim") || trimmed.eq_ignore_ascii_case("simulated") {
        return Ok(TransportConfig::Simulated { node_id: 1 });
    }
    if let Some(rest) = trimmed.strip_prefix("sim:") {
        let nid = rest.parse::<u8>().unwrap_or(1);
        return Ok(TransportConfig::Simulated { node_id: nid });
    }
    if let Some(rest) = trimmed.strip_prefix("serial:") {
        let (port, baud) = rest
            .rsplit_once(':')
            .and_then(|(p, b)| b.parse::<u32>().ok().map(|bv| (p, bv)))
            .unwrap_or((rest, 115_200));
        return Ok(TransportConfig::Serial {
            port: port.to_string(),
            baud,
        });
    }
    if let Some(rest) = trimmed.strip_prefix("multibus:") {
        let (port, baud) = rest
            .rsplit_once(':')
            .and_then(|(p, b)| b.parse::<u32>().ok().map(|bv| (p, bv)))
            .unwrap_or((rest, 115_200));
        return Ok(TransportConfig::UartMultibus {
            port: port.to_string(),
            baud,
        });
    }
    if let Some(rest) = trimmed.strip_prefix("i2c:") {
        let (bus, addr) = rest
            .rsplit_once(':')
            .map(|(b, a)| {
                let parsed = u8::from_str_radix(a.trim_start_matches("0x"), 16)
                    .or_else(|_| a.parse::<u8>())
                    .unwrap_or(0x20);
                (b, parsed)
            })
            .unwrap_or((rest, 0x20));
        return Ok(TransportConfig::I2c {
            bus: bus.to_string(),
            address: addr,
        });
    }
    if let Some(rest) = trimmed.strip_prefix("can:") {
        let (iface, bitrate) = rest
            .rsplit_once(':')
            .and_then(|(i, b)| b.parse::<u32>().ok().map(|bv| (i, bv)))
            .unwrap_or((rest, 1_000_000));
        return Ok(TransportConfig::Can {
            interface: iface.to_string(),
            bitrate,
        });
    }
    Err(format!(
        "Invalid --connect spec '{spec}'. Expected sim, serial:<dev>[:baud], multibus:<dev>[:baud], i2c:<bus>[:addr], or can:<iface>[:bitrate]"
    ))
}

fn is_loopback_host(bind: &str) -> bool {
    matches!(bind, "127.0.0.1" | "localhost" | "::1" | "[::1]")
}

fn main() {
    let args = match parse_args() {
        Ok(a) => a,
        Err(e) => {
            eprintln!("error: {e}");
            std::process::exit(2);
        }
    };

    let ceilings = SafetyCeilings {
        max_voltage_v: args.max_voltage,
        max_current_a: args.max_current,
        max_velocity_rad_s: args.max_velocity,
        max_lease_ttl_secs: args.lease_secs.max(1),
        read_only_locked: args.read_only,
    };
    let policy = SafetyPolicy {
        max_voltage_v: args.max_voltage,
        max_current_a: args.max_current,
        max_velocity_rad_s: args.max_velocity,
        lease_ttl_secs: args.lease_secs.max(1),
        read_only: args.read_only,
        remote_motion_paused: false,
    };

    let session = WorkbenchSession::new(SessionConfig {
        safety_policy: policy,
        safety_ceilings: ceilings,
        audit_log_path: args.audit_log.clone(),
        initial_board: args.board.clone(),
    });

    if let Some(ref spec) = args.connect {
        match parse_connect_spec(spec) {
            Ok(cfg) => {
                if let Err(e) = session.connect("cli-startup", cfg) {
                    eprintln!("warning: startup --connect failed: {e}");
                }
            }
            Err(e) => {
                eprintln!("error: {e}");
                std::process::exit(2);
            }
        }
    }

    match args.transport.trim().to_ascii_lowercase().as_str() {
        "stdio" => {
            if let Err(e) = stdio::run_stdio(Arc::clone(&session)) {
                eprintln!("stdio transport error: {e}");
                std::process::exit(1);
            }
        }
        "http" | "sse" | "streamable-http" => {
            if !is_loopback_host(&args.bind) && args.auth_token.is_none() {
                eprintln!(
                    "error: refusing to bind non-loopback host '{}' without --auth-token or BARECONFIG_MCP_TOKEN",
                    args.bind
                );
                std::process::exit(2);
            }
            let bind_addr = format!("{}:{}", args.bind, args.port);
            match McpServer::spawn_with_session(
                Arc::clone(&session),
                bind_addr,
                args.auth_token.clone(),
            ) {
                Ok(server) => {
                    eprintln!(
                        "bareconfig-mcp listening on {} (Streamable HTTP: {}, Legacy SSE: {})",
                        server.bind_addr,
                        server.streamable_url(),
                        server.sse_url()
                    );
                    loop {
                        thread::sleep(Duration::from_secs(1));
                    }
                }
                Err(e) => {
                    eprintln!("error: failed to start HTTP MCP server: {e}");
                    std::process::exit(1);
                }
            }
        }
        other => {
            eprintln!("error: unsupported --transport '{other}'. Expected 'stdio' or 'http'.");
            std::process::exit(2);
        }
    }
}
