//! Host-side `barefoc_master::Transport` adapters and OS adapter/probe auto-detection.
//!
//! Supports Linux Serial (`/dev/ttyACM*`, `/dev/ttyUSB*`), Linux I2C (`/dev/i2c-*`),
//! Linux I3C (`/dev/i3c-*`), Linux SocketCAN (`can*`), and `probe-rs` SWD probe
//! discovery.

#[cfg(not(target_arch = "wasm32"))]
use std::process::Command;

use barefoc_master::{Transport, TransportError};

#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum AdapterKind {
    Serial,
    I2c,
    I3c,
    Can,
    ProbeRs,
    WifiUdp,
}

impl AdapterKind {
    pub const fn all() -> [AdapterKind; 6] {
        [
            AdapterKind::Serial,
            AdapterKind::I2c,
            AdapterKind::I3c,
            AdapterKind::Can,
            AdapterKind::ProbeRs,
            AdapterKind::WifiUdp,
        ]
    }

    pub const fn title(self) -> &'static str {
        match self {
            AdapterKind::Serial => "USB Serial (UART)",
            AdapterKind::I2c => "I2C Bus",
            AdapterKind::I3c => "I3C Bus",
            AdapterKind::Can => "SocketCAN",
            AdapterKind::ProbeRs => "SWD Debug Probe",
            AdapterKind::WifiUdp => "Wi-Fi UDP (Passthrough)",
        }
    }

    pub const fn subtitle(self) -> &'static str {
        match self {
            AdapterKind::Serial => "USB CDC-ACM, FTDI, CP210x, CH340 & WebSerial",
            AdapterKind::I2c => "External USB-to-I2C adapters & passthrough bridges (RockyControl)",
            AdapterKind::I3c => "Linux /dev/i3c-* bus controller (1–12.5 MHz)",
            AdapterKind::Can => "Linux SocketCAN (can0 / vcan0) FDCAN & Classic CAN",
            AdapterKind::ProbeRs => "ST-Link, Raspberry Pi Debugprobe, WCH-Link (probe-rs)",
            AdapterKind::WifiUdp => "Wireless BareBoot passthrough bridge (UDP :7779)",
        }
    }

    pub const fn transport_id(self) -> usize {
        match self {
            AdapterKind::Serial => 1,
            AdapterKind::I2c => 2,
            AdapterKind::I3c => 3,
            AdapterKind::Can => 4,
            AdapterKind::ProbeRs => 5,
            AdapterKind::WifiUdp => 6,
        }
    }
}

/// Default Wi-Fi SoftAP passthrough endpoint exposed by `rk-esp32s3` / `rk-rp2350`.
pub const DEFAULT_WIFI_PASSTHROUGH_ENDPOINT: &str = "udp://192.168.4.1:7779";
/// Default UDP port for BareBoot passthrough over Wi-Fi / USB-Net.
pub const DEFAULT_WIFI_PASSTHROUGH_PORT: u16 = 7779;

/// Normalizes a user-supplied host/address (`"192.168.4.1"`, `"192.168.4.1:7779"`,
/// or `"udp://192.168.4.1:7779"`) into a canonical `udp://<host>:<port>` URI.
pub fn normalize_udp_passthrough_endpoint(input: &str) -> String {
    let trimmed = input.trim();
    if trimmed.is_empty() {
        return DEFAULT_WIFI_PASSTHROUGH_ENDPOINT.to_string();
    }
    let without_scheme = trimmed
        .strip_prefix("udp://")
        .or_else(|| trimmed.strip_prefix("UDP://"))
        .unwrap_or(trimmed);
    if without_scheme.contains(':') {
        format!("udp://{without_scheme}")
    } else {
        format!("udp://{without_scheme}:{DEFAULT_WIFI_PASSTHROUGH_PORT}")
    }
}

#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct DetectedAdapter {
    pub kind: AdapterKind,
    pub label: String,
    pub path_or_id: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum TransportAvailability {
    /// One or more physical devices/ports detected and ready to connect.
    Ready,
    /// Browser WebSerial is available; user can click to pick a physical USB serial port.
    BrowserPickerReady,
    /// Transport is supported on this host, but no devices were found on the last scan.
    NoDevices,
    /// Transport requires the native desktop binary (not exposed by browser sandbox).
    DesktopOnly,
    /// Browser runtime does not expose WebSerial (e.g. Firefox/Safari or restricted context).
    BrowserUnsupported,
}

#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct TransportProbeEntry {
    pub kind: AdapterKind,
    pub availability: TransportAvailability,
    pub status_detail: String,
    pub adapters: Vec<DetectedAdapter>,
}

#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct TransportScanReport {
    pub entries: Vec<TransportProbeEntry>,
    pub scan_count: u32,
    pub status_message: String,
}

impl TransportScanReport {
    pub fn total_connectable_devices(&self) -> usize {
        self.entries.iter().map(|e| e.adapters.len()).sum()
    }

    pub fn supported_transport_count(&self) -> usize {
        self.entries
            .iter()
            .filter(|e| {
                !matches!(
                    e.availability,
                    TransportAvailability::DesktopOnly | TransportAvailability::BrowserUnsupported
                )
            })
            .count()
    }

    pub fn entry_mut(&mut self, kind: AdapterKind) -> Option<&mut TransportProbeEntry> {
        self.entries.iter_mut().find(|e| e.kind == kind)
    }

    pub fn all_adapters(&self) -> Vec<DetectedAdapter> {
        self.entries
            .iter()
            .flat_map(|e| e.adapters.iter().cloned())
            .collect()
    }
}

/// Scans `/dev` for USB-to-UART / CDC-ACM serial ports.
pub fn detect_serial_ports() -> Vec<String> {
    let mut ports = Vec::new();
    #[cfg(target_os = "linux")]
    if let Ok(entries) = std::fs::read_dir("/dev") {
        for entry in entries.flatten() {
            let name = entry.file_name();
            let s = name.to_string_lossy();
            if s.starts_with("ttyACM") || s.starts_with("ttyUSB") {
                ports.push(format!("/dev/{s}"));
            }
        }
    }
    ports.sort();
    ports
}

/// Returns `true` if a Linux `i2c-dev` adapter looks like an external USB-to-I2C
/// adapter (or user-facing header bus) rather than an internal GPU/display/SMBus/
/// touchpad chipset controller.
pub fn is_external_i2c_adapter_name(name: &str) -> bool {
    let n = name.trim().to_ascii_lowercase();
    if n.is_empty() {
        return false;
    }
    // Always exclude known internal host/GPU/display/chipset I2C controllers.
    const INTERNAL_PREFIXES: &[&str] = &[
        "i915 gmbus",
        "aux ",
        "nvidia i2c",
        "amdgpu dm ",
        "nouveau",
        "radeon",
        "smbus i801",
        "smbus piix4",
        "smbus ismt",
        "synopsys designware",
        "int34",
        "hid-over-i2c",
    ];
    if INTERNAL_PREFIXES.iter().any(|p| n.contains(p)) {
        return false;
    }
    // Explicitly allow known external USB-to-I2C bridge drivers.
    const USB_I2C_KEYWORDS: &[&str] = &[
        "ch341",
        "ftdi",
        "ft232",
        "ft2232",
        "cp2112",
        "mcp2221",
        "i2c-tiny-usb",
        "tinyusb",
        "dln2",
        "diolan",
        "robot",
        "usb",
    ];
    USB_I2C_KEYWORDS.iter().any(|k| n.contains(k))
}

#[cfg(target_os = "linux")]
fn i2c_sysfs_name(bus_name: &str) -> String {
    let path = format!("/sys/class/i2c-dev/{bus_name}/name");
    std::fs::read_to_string(path).unwrap_or_default()
}

#[cfg(target_os = "linux")]
fn i2c_is_usb_backed(bus_name: &str) -> bool {
    let dev_path = format!("/sys/class/i2c-dev/{bus_name}/device");
    std::fs::canonicalize(dev_path)
        .map(|p| p.to_string_lossy().contains("/usb"))
        .unwrap_or(false)
}

/// Scans `/dev` for external USB-to-I2C `i2c-dev` buses, filtering out internal
/// motherboard/GPU/display/AUX/SMBus adapters so beginners only see real
/// connectable motor-control adapters.
pub fn detect_i2c_buses() -> Vec<String> {
    let mut buses = Vec::new();
    #[cfg(target_os = "linux")]
    if let Ok(entries) = std::fs::read_dir("/dev") {
        for entry in entries.flatten() {
            let name = entry.file_name();
            let s = name.to_string_lossy();
            if s.starts_with("i2c-") {
                let adapter_name = i2c_sysfs_name(&s);
                if is_external_i2c_adapter_name(&adapter_name) || i2c_is_usb_backed(&s) {
                    buses.push(format!("/dev/{s}"));
                }
            }
        }
    }
    buses.sort();
    buses
}

/// Safely probes detected USB serial ports for `bareboot-passthrough` bridges
/// (such as RockyControl's USB-to-I2C interface) and returns `(port, discovered_addrs)`.
///
/// Uses a short 120 ms timeout so non-passthrough serial devices are skipped
/// quickly without hanging discovery.
pub fn detect_passthrough_bridges() -> Vec<(String, Vec<u8>)> {
    #[cfg(target_arch = "wasm32")]
    {
        Vec::new()
    }
    #[cfg(not(target_arch = "wasm32"))]
    {
        let mut found = Vec::new();
        for port in detect_serial_ports() {
            let Ok(mut bus) =
                bareboot_client::open_passthrough(&port, std::time::Duration::from_millis(120))
            else {
                continue;
            };
            let mut addrs = Vec::new();
            if let Ok(mask) = bus.session_mut().scan_bus(0) {
                for addr in 0x08u8..=0x77 {
                    if mask.contains(addr) {
                        addrs.push(addr);
                    }
                }
            }
            let _ = bus.exit();
            found.push((port, addrs));
        }
        found
    }
}

/// Scans `/dev` for Linux `i3c` controller buses.
pub fn detect_i3c_buses() -> Vec<String> {
    let mut buses = Vec::new();
    #[cfg(target_os = "linux")]
    if let Ok(entries) = std::fs::read_dir("/dev") {
        for entry in entries.flatten() {
            let name = entry.file_name();
            let s = name.to_string_lossy();
            if s.starts_with("i3c-") {
                buses.push(format!("/dev/{s}"));
            }
        }
    }
    buses.sort();
    buses
}

/// Scans `/sys/class/net` for SocketCAN interfaces.
pub fn detect_can_interfaces() -> Vec<String> {
    let mut ifaces = Vec::new();
    #[cfg(target_os = "linux")]
    if let Ok(entries) = std::fs::read_dir("/sys/class/net") {
        for entry in entries.flatten() {
            let name = entry.file_name();
            let s = name.to_string_lossy();
            if s.starts_with("can") || s.starts_with("vcan") {
                ifaces.push(s.to_string());
            }
        }
    }
    ifaces.sort();
    ifaces
}

/// Queries `probe-rs list` for connected SWD/JTAG debug probes (e.g. Raspberry Pi Debugprobe, ST-Link, WCH-Link).
pub fn detect_probes() -> Vec<String> {
    #[cfg(target_arch = "wasm32")]
    {
        Vec::new()
    }
    #[cfg(not(target_arch = "wasm32"))]
    {
        let Ok(output) = Command::new("probe-rs").arg("list").output() else {
            return Vec::new();
        };
        if !output.status.success() {
            return Vec::new();
        }
        let stdout = String::from_utf8_lossy(&output.stdout);
        stdout
            .lines()
            .map(str::trim)
            .filter(|line| !line.is_empty() && !line.starts_with("The following") && !line.starts_with("No debug"))
            .map(ToString::to_string)
            .collect()
    }
}

/// Auto-detects all physical adapters and debug probes connected to the host.
pub fn auto_detect_adapters() -> Vec<DetectedAdapter> {
    let mut out = Vec::new();
    for port in detect_serial_ports() {
        out.push(DetectedAdapter {
            kind: AdapterKind::Serial,
            label: format!("USB Serial ({port})"),
            path_or_id: port,
        });
    }
    for bus in detect_i2c_buses() {
        out.push(DetectedAdapter {
            kind: AdapterKind::I2c,
            label: format!("I2C Bus ({bus})"),
            path_or_id: bus,
        });
    }
    for bus in detect_i3c_buses() {
        out.push(DetectedAdapter {
            kind: AdapterKind::I3c,
            label: format!("I3C Bus ({bus})"),
            path_or_id: bus,
        });
    }
    for iface in detect_can_interfaces() {
        out.push(DetectedAdapter {
            kind: AdapterKind::Can,
            label: format!("SocketCAN ({iface})"),
            path_or_id: iface,
        });
    }
    for probe in detect_probes() {
        out.push(DetectedAdapter {
            kind: AdapterKind::ProbeRs,
            label: format!("SWD Probe ({probe})"),
            path_or_id: probe,
        });
    }
    out
}

/// Checks whether WebSerial (`navigator.serial`) is exposed in the current browser runtime.
#[cfg(target_arch = "wasm32")]
pub fn is_webserial_available() -> bool {
    use wasm_bindgen::JsValue;
    let Some(win) = web_sys::window() else {
        return false;
    };
    let nav = win.navigator();
    js_sys::Reflect::has(&nav, &JsValue::from_str("serial")).unwrap_or(false)
        && js_sys::Reflect::get(&nav, &JsValue::from_str("serial"))
            .map(|v| !v.is_undefined() && !v.is_null())
            .unwrap_or(false)
}

/// Checks all supported hardware transports and builds a structured availability report.
/// Scans all supported transports using the existing full probe (including
/// short-timeout probing of serial ports for `bareboot-passthrough` bridges).
///
/// Only call this when disconnected; use [`scan_all_transports_os_only`] when
/// a port may already be open in the worker.
pub fn scan_all_transports(prev_scan_count: u32) -> TransportScanReport {
    scan_all_transports_impl(prev_scan_count, true, &[])
}

/// Scans all supported transports using **OS enumeration only**.
///
/// Never opens, probes, or sends exit commands to any serial port or bus
/// adapter so an active worker connection is completely undisturbed.
/// Previously discovered passthrough bridge adapters in `existing_passthrough`
/// whose port still exists in `/dev` are preserved so their UI label does not
/// flicker.
pub fn scan_all_transports_os_only(
    prev_scan_count: u32,
    existing_passthrough: &[DetectedAdapter],
) -> TransportScanReport {
    scan_all_transports_impl(prev_scan_count, false, existing_passthrough)
}

fn scan_all_transports_impl(
    prev_scan_count: u32,
    probe_passthrough: bool,
    existing_passthrough: &[DetectedAdapter],
) -> TransportScanReport {
    let scan_count = prev_scan_count.saturating_add(1);

    #[cfg(target_arch = "wasm32")]
    {
        let webserial_ok = is_webserial_available();
        let serial_entry = if webserial_ok {
            TransportProbeEntry {
                kind: AdapterKind::Serial,
                availability: TransportAvailability::BrowserPickerReady,
                status_detail: "WebSerial ready — pick a USB serial port or refresh authorized devices".to_string(),
                adapters: Vec::new(),
            }
        } else {
            TransportProbeEntry {
                kind: AdapterKind::Serial,
                availability: TransportAvailability::BrowserUnsupported,
                status_detail: "WebSerial not exposed in this browser (use Chrome/Edge or native desktop)".to_string(),
                adapters: Vec::new(),
            }
        };

        let entries = vec![
            serial_entry,
            TransportProbeEntry {
                kind: AdapterKind::I2c,
                availability: TransportAvailability::DesktopOnly,
                status_detail: "Desktop app only (Linux /dev/i2c-*)".to_string(),
                adapters: Vec::new(),
            },
            TransportProbeEntry {
                kind: AdapterKind::I3c,
                availability: TransportAvailability::DesktopOnly,
                status_detail: "Desktop app only (Linux /dev/i3c-*)".to_string(),
                adapters: Vec::new(),
            },
            TransportProbeEntry {
                kind: AdapterKind::Can,
                availability: TransportAvailability::DesktopOnly,
                status_detail: "Desktop app only (Linux SocketCAN)".to_string(),
                adapters: Vec::new(),
            },
            TransportProbeEntry {
                kind: AdapterKind::ProbeRs,
                availability: TransportAvailability::DesktopOnly,
                status_detail: "Desktop app only (probe-rs SWD)".to_string(),
                adapters: Vec::new(),
            },
            TransportProbeEntry {
                kind: AdapterKind::WifiUdp,
                availability: TransportAvailability::DesktopOnly,
                status_detail: "Desktop/Mobile app only (UDP :7779)".to_string(),
                adapters: Vec::new(),
            },
        ];

        let transport_count = AdapterKind::all().len();
        let status_message = if webserial_ok {
            format!("Checked {transport_count} transports · WebSerial ready for USB Serial (I2C/I3C/CAN/SWD/Wi-Fi require desktop)")
        } else {
            format!("Checked {transport_count} transports · Browser sandbox has no direct hardware bus access")
        };

        return TransportScanReport {
            entries,
            scan_count,
            status_message,
        };
    }

    #[cfg(not(target_arch = "wasm32"))]
    {
        let os_serial_ports = detect_serial_ports();
        let (mut i2c_adapters, passthrough_ports): (Vec<DetectedAdapter>, Vec<String>) =
            if probe_passthrough {
                let passthrough_bridges = detect_passthrough_bridges();
                let ports: Vec<String> =
                    passthrough_bridges.iter().map(|(p, _)| p.clone()).collect();
                let adapters = passthrough_bridges
                    .into_iter()
                    .map(|(port, addrs)| {
                        let label = if addrs.is_empty() {
                            format!("USB-to-I2C Bridge ({port}) · no nodes yet")
                        } else {
                            let list = addrs
                                .iter()
                                .map(|a| format!("0x{a:02X}"))
                                .collect::<Vec<_>>()
                                .join(", ");
                            format!(
                                "USB-to-I2C Bridge ({}) · {} device{}: {list}",
                                port,
                                addrs.len(),
                                if addrs.len() == 1 { "" } else { "s" }
                            )
                        };
                        DetectedAdapter {
                            kind: AdapterKind::I2c,
                            label,
                            path_or_id: port,
                        }
                    })
                    .collect();
                (adapters, ports)
            } else {
                let preserved: Vec<DetectedAdapter> = existing_passthrough
                    .iter()
                    .filter(|a| {
                        a.kind == AdapterKind::I2c && os_serial_ports.contains(&a.path_or_id)
                    })
                    .cloned()
                    .collect();
                let ports: Vec<String> = preserved.iter().map(|a| a.path_or_id.clone()).collect();
                (preserved, ports)
            };

        let serial_adapters: Vec<DetectedAdapter> = os_serial_ports
            .into_iter()
            .filter(|port| !passthrough_ports.contains(port))
            .map(|port| DetectedAdapter {
                kind: AdapterKind::Serial,
                label: format!("USB Serial ({port})"),
                path_or_id: port,
            })
            .collect();
        i2c_adapters.extend(detect_i2c_buses().into_iter().map(|bus| DetectedAdapter {
            kind: AdapterKind::I2c,
            label: format!("USB-to-I2C Adapter ({bus})"),
            path_or_id: bus,
        }));
        let i3c_adapters: Vec<DetectedAdapter> = detect_i3c_buses()
            .into_iter()
            .map(|bus| DetectedAdapter {
                kind: AdapterKind::I3c,
                label: format!("I3C Bus ({bus})"),
                path_or_id: bus,
            })
            .collect();
        let can_adapters: Vec<DetectedAdapter> = detect_can_interfaces()
            .into_iter()
            .map(|iface| DetectedAdapter {
                kind: AdapterKind::Can,
                label: format!("SocketCAN ({iface})"),
                path_or_id: iface,
            })
            .collect();
        let probe_adapters: Vec<DetectedAdapter> = detect_probes()
            .into_iter()
            .map(|probe| DetectedAdapter {
                kind: AdapterKind::ProbeRs,
                label: format!("SWD Probe ({probe})"),
                path_or_id: probe,
            })
            .collect();

        let make_entry = |kind: AdapterKind, adapters: Vec<DetectedAdapter>, empty_msg: &str| {
            let count = adapters.len();
            if count > 0 {
                TransportProbeEntry {
                    kind,
                    availability: TransportAvailability::Ready,
                    status_detail: format!("{count} connectable device{} detected", if count == 1 { "" } else { "s" }),
                    adapters,
                }
            } else {
                TransportProbeEntry {
                    kind,
                    availability: TransportAvailability::NoDevices,
                    status_detail: empty_msg.to_string(),
                    adapters,
                }
            }
        };

        let mut wifi_adapters: Vec<DetectedAdapter> = bareboot_passthrough::udp::discover_udp_bridges(
            DEFAULT_WIFI_PASSTHROUGH_PORT,
            std::time::Duration::from_millis(150),
        )
        .into_iter()
        .map(|bridge| {
            let endpoint = format!("udp://{}:{}", bridge.addr.ip(), bridge.addr.port());
            let bus_summary = if bridge.buses.is_empty() {
                "no buses".to_string()
            } else {
                format!(
                    "{} bus{}",
                    bridge.buses.len(),
                    if bridge.buses.len() == 1 { "" } else { "es" }
                )
            };
            DetectedAdapter {
                kind: AdapterKind::WifiUdp,
                label: format!(
                    "Wi-Fi Bridge ({}:{}) · {bus_summary}",
                    bridge.addr.ip(),
                    bridge.addr.port()
                ),
                path_or_id: endpoint,
            }
        })
        .collect();
        let wifi_discovered_count = wifi_adapters.len();
        if !wifi_adapters
            .iter()
            .any(|a| a.path_or_id == DEFAULT_WIFI_PASSTHROUGH_ENDPOINT)
        {
            wifi_adapters.push(DetectedAdapter {
                kind: AdapterKind::WifiUdp,
                label: "Wi-Fi AP Default (:7779)".to_string(),
                path_or_id: DEFAULT_WIFI_PASSTHROUGH_ENDPOINT.to_string(),
            });
        }
        let wifi_entry = if wifi_discovered_count > 0 {
            TransportProbeEntry {
                kind: AdapterKind::WifiUdp,
                availability: TransportAvailability::Ready,
                status_detail: format!(
                    "{wifi_discovered_count} Wi-Fi bridge{} discovered on UDP :{DEFAULT_WIFI_PASSTHROUGH_PORT}",
                    if wifi_discovered_count == 1 { "" } else { "s" }
                ),
                adapters: wifi_adapters,
            }
        } else {
            TransportProbeEntry {
                kind: AdapterKind::WifiUdp,
                availability: TransportAvailability::NoDevices,
                status_detail: format!(
                    "No bridges answered UDP discovery (default {DEFAULT_WIFI_PASSTHROUGH_ENDPOINT})"
                ),
                adapters: wifi_adapters,
            }
        };

        let entries = vec![
            make_entry(AdapterKind::Serial, serial_adapters, "No /dev/ttyACM* or /dev/ttyUSB* ports found"),
            make_entry(AdapterKind::I2c, i2c_adapters, "No USB-to-I2C adapter or passthrough bridge connected"),
            make_entry(AdapterKind::I3c, i3c_adapters, "No /dev/i3c-* controllers detected"),
            make_entry(AdapterKind::Can, can_adapters, "No can* / vcan* SocketCAN interfaces up"),
            make_entry(AdapterKind::ProbeRs, probe_adapters, "No SWD debug probes reported by probe-rs"),
            wifi_entry,
        ];

        let total_devices: usize = entries.iter().map(|e| e.adapters.len()).sum();
        let transport_count = AdapterKind::all().len();
        let status_message = if total_devices > 0 {
            format!(
                "Checked {transport_count} transports · {total_devices} connectable device{} found",
                if total_devices == 1 { "" } else { "s" }
            )
        } else {
            format!("Checked {transport_count} transports · No physical adapters detected yet (plug in hardware and Refresh)")
        };

        TransportScanReport {
            entries,
            scan_count,
            status_message,
        }
    }
}

/// Async browser WebSerial discovery / port-picker result delivered back to the UI thread.
#[derive(Debug, Clone)]
pub enum WebSerialEvent {
    AuthorizedPorts(Result<Vec<DetectedAdapter>, String>),
    PickedPort(Result<DetectedAdapter, String>),
}

#[cfg(target_arch = "wasm32")]
fn describe_webserial_port(port: &wasm_bindgen::JsValue, index: usize) -> DetectedAdapter {
    use wasm_bindgen::JsValue;
    let mut vid: Option<u32> = None;
    let mut pid: Option<u32> = None;
    if let Ok(get_info_fn) = js_sys::Reflect::get(port, &JsValue::from_str("getInfo")) {
        if let Some(func) = get_info_fn.dyn_ref::<js_sys::Function>() {
            if let Ok(info) = func.call0(port) {
                vid = js_sys::Reflect::get(&info, &JsValue::from_str("usbVendorId"))
                    .ok()
                    .and_then(|v| v.as_f64())
                    .map(|n| n as u32);
                pid = js_sys::Reflect::get(&info, &JsValue::from_str("usbProductId"))
                    .ok()
                    .and_then(|v| v.as_f64())
                    .map(|n| n as u32);
            }
        }
    }
    match (vid, pid) {
        (Some(v), Some(p)) => DetectedAdapter {
            kind: AdapterKind::Serial,
            label: format!("WebSerial USB ({v:04X}:{p:04X})"),
            path_or_id: format!("webserial://usb/{v:04x}:{p:04x}"),
        },
        _ => DetectedAdapter {
            kind: AdapterKind::Serial,
            label: format!("WebSerial Port #{}", index + 1),
            path_or_id: format!("webserial://port/{}", index + 1),
        },
    }
}

#[cfg(target_arch = "wasm32")]
use wasm_bindgen::JsCast;

/// Enumerates previously-authorized WebSerial ports via `navigator.serial.getPorts()`.
#[cfg(target_arch = "wasm32")]
pub fn spawn_webserial_list_ports(tx: std::sync::mpsc::Sender<WebSerialEvent>) {
    use wasm_bindgen::JsValue;
    if !is_webserial_available() {
        let _ = tx.send(WebSerialEvent::AuthorizedPorts(Err(
            "WebSerial API is not available in this browser".to_string(),
        )));
        return;
    }
    let Some(win) = web_sys::window() else {
        return;
    };
    let nav = win.navigator();
    let Ok(serial) = js_sys::Reflect::get(&nav, &JsValue::from_str("serial")) else {
        let _ = tx.send(WebSerialEvent::AuthorizedPorts(Err(
            "Unable to access navigator.serial".to_string(),
        )));
        return;
    };
    let Ok(get_ports_val) = js_sys::Reflect::get(&serial, &JsValue::from_str("getPorts")) else {
        let _ = tx.send(WebSerialEvent::AuthorizedPorts(Err(
            "navigator.serial.getPorts is unavailable".to_string(),
        )));
        return;
    };
    let Some(get_ports_fn) = get_ports_val.dyn_ref::<js_sys::Function>() else {
        let _ = tx.send(WebSerialEvent::AuthorizedPorts(Err(
            "navigator.serial.getPorts is not callable".to_string(),
        )));
        return;
    };
    let promise_val = match get_ports_fn.call0(&serial) {
        Ok(v) => v,
        Err(err) => {
            let msg = err
                .as_string()
                .unwrap_or_else(|| "Failed to query WebSerial ports".to_string());
            let _ = tx.send(WebSerialEvent::AuthorizedPorts(Err(msg)));
            return;
        }
    };
    let Ok(promise) = promise_val.dyn_into::<js_sys::Promise>() else {
        let _ = tx.send(WebSerialEvent::AuthorizedPorts(Err(
            "WebSerial getPorts did not return a Promise".to_string(),
        )));
        return;
    };
    wasm_bindgen_futures::spawn_local(async move {
        match wasm_bindgen_futures::JsFuture::from(promise).await {
            Ok(val) => {
                let mut ports = Vec::new();
                if let Some(arr) = val.dyn_ref::<js_sys::Array>() {
                    for i in 0..arr.length() {
                        let item = arr.get(i);
                        ports.push(describe_webserial_port(&item, i as usize));
                    }
                }
                let _ = tx.send(WebSerialEvent::AuthorizedPorts(Ok(ports)));
            }
            Err(err) => {
                let msg = js_sys::Reflect::get(&err, &JsValue::from_str("message"))
                    .ok()
                    .and_then(|v| v.as_string())
                    .or_else(|| err.as_string())
                    .unwrap_or_else(|| "Browser blocked WebSerial port enumeration".to_string());
                let _ = tx.send(WebSerialEvent::AuthorizedPorts(Err(msg)));
            }
        }
    });
}

/// Opens the browser's native WebSerial port picker (`navigator.serial.requestPort()`).
#[cfg(target_arch = "wasm32")]
pub fn spawn_webserial_request_port(tx: std::sync::mpsc::Sender<WebSerialEvent>) {
    use wasm_bindgen::JsValue;
    if !is_webserial_available() {
        let _ = tx.send(WebSerialEvent::PickedPort(Err(
            "WebSerial requires Chrome or Edge over HTTPS".to_string(),
        )));
        return;
    }
    let Some(win) = web_sys::window() else {
        return;
    };
    let nav = win.navigator();
    let Ok(serial) = js_sys::Reflect::get(&nav, &JsValue::from_str("serial")) else {
        let _ = tx.send(WebSerialEvent::PickedPort(Err(
            "Unable to access navigator.serial".to_string(),
        )));
        return;
    };
    let Ok(req_val) = js_sys::Reflect::get(&serial, &JsValue::from_str("requestPort")) else {
        let _ = tx.send(WebSerialEvent::PickedPort(Err(
            "navigator.serial.requestPort is unavailable".to_string(),
        )));
        return;
    };
    let Some(req_fn) = req_val.dyn_ref::<js_sys::Function>() else {
        let _ = tx.send(WebSerialEvent::PickedPort(Err(
            "navigator.serial.requestPort is not callable".to_string(),
        )));
        return;
    };
    let promise_val = match req_fn.call0(&serial) {
        Ok(v) => v,
        Err(err) => {
            let msg = err
                .as_string()
                .unwrap_or_else(|| "Failed to open WebSerial port picker".to_string());
            let _ = tx.send(WebSerialEvent::PickedPort(Err(msg)));
            return;
        }
    };
    let Ok(promise) = promise_val.dyn_into::<js_sys::Promise>() else {
        let _ = tx.send(WebSerialEvent::PickedPort(Err(
            "WebSerial requestPort did not return a Promise".to_string(),
        )));
        return;
    };
    wasm_bindgen_futures::spawn_local(async move {
        match wasm_bindgen_futures::JsFuture::from(promise).await {
            Ok(port) => {
                let adapter = describe_webserial_port(&port, 0);
                let _ = tx.send(WebSerialEvent::PickedPort(Ok(adapter)));
            }
            Err(err) => {
                let msg = js_sys::Reflect::get(&err, &JsValue::from_str("message"))
                    .ok()
                    .and_then(|v| v.as_string())
                    .or_else(|| err.as_string())
                    .unwrap_or_else(|| "No WebSerial port selected".to_string());
                let _ = tx.send(WebSerialEvent::PickedPort(Err(msg)));
            }
        }
    });
}

// ---------------------------------------------------------------------------
// Linux Serial (`StreamTransport` framing)
// ---------------------------------------------------------------------------
#[cfg(target_os = "linux")]
pub struct LinuxSerialTransport {
    file: std::fs::File,
}

#[cfg(target_os = "linux")]
impl LinuxSerialTransport {
    pub fn open(port: &str, baud: u32) -> Result<Self, String> {
        use std::os::unix::io::AsRawFd;

        let file = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .open(port)
            .map_err(|e| format!("failed to open serial port {port}: {e}"))?;

        let fd = file.as_raw_fd();
        unsafe {
            let mut termios: libc::termios = std::mem::zeroed();
            if libc::tcgetattr(fd, &mut termios) != 0 {
                return Err(format!("tcgetattr failed on {port}"));
            }
            libc::cfmakeraw(&mut termios);
            let speed = match baud {
                9600 => libc::B9600,
                19200 => libc::B19200,
                38400 => libc::B38400,
                57600 => libc::B57600,
                115200 => libc::B115200,
                230400 => libc::B230400,
                460800 => libc::B460800,
                921600 => libc::B921600,
                1_000_000 => libc::B1000000,
                2_000_000 => libc::B2000000,
                _ => libc::B115200,
            };
            libc::cfsetispeed(&mut termios, speed);
            libc::cfsetospeed(&mut termios, speed);
            termios.c_cc[libc::VMIN as usize] = 0;
            termios.c_cc[libc::VTIME as usize] = 1; // 100ms read timeout

            if libc::tcsetattr(fd, libc::TCSANOW, &termios) != 0 {
                return Err(format!("tcsetattr failed on {port}"));
            }
            libc::tcflush(fd, libc::TCIFLUSH);
        }
        Ok(Self { file })
    }

    fn build_frame(node: u8, reg: u16, payload: &[u8]) -> Result<Vec<u8>, TransportError<String>> {
        if payload.len() > barefoc_master::MAX_STREAM_PAYLOAD {
            return Err(TransportError::BufferTooSmall);
        }
        let [reg_hi, reg_lo] = reg.to_be_bytes();
        let mut frame = Vec::with_capacity(6 + payload.len());
        frame.push(0xA5);
        frame.push(node);
        frame.push(reg_hi);
        frame.push(reg_lo);
        frame.push(payload.len() as u8);
        frame.extend_from_slice(payload);
        let checksum = frame.iter().fold(0u8, |acc, &b| acc ^ b);
        frame.push(checksum);
        Ok(frame)
    }

    fn read_response(&mut self, expected_node: u8, expected_reg: u16, out: &mut [u8]) -> Result<(), TransportError<String>> {
        use std::io::Read;
        let mut hdr = [0u8; 5];
        self.file
            .read_exact(&mut hdr)
            .map_err(|e| TransportError::Bus(format!("serial header read: {e}")))?;
        if hdr[0] != 0xA5 || hdr[1] != expected_node || u16::from_be_bytes([hdr[2], hdr[3]]) != expected_reg {
            return Err(TransportError::Protocol("unexpected stream response header"));
        }
        let len = hdr[4] as usize;
        if len != out.len() {
            return Err(TransportError::Protocol("stream response length mismatch"));
        }
        if len > 0 {
            self.file
                .read_exact(out)
                .map_err(|e| TransportError::Bus(format!("serial payload read: {e}")))?;
        }
        let mut csum = [0u8; 1];
        self.file
            .read_exact(&mut csum)
            .map_err(|e| TransportError::Bus(format!("serial checksum read: {e}")))?;
        let computed = hdr
            .iter()
            .chain(out.iter())
            .fold(0u8, |acc, &b| acc ^ b);
        if computed != csum[0] {
            return Err(TransportError::Protocol("stream checksum mismatch"));
        }
        Ok(())
    }
}

#[cfg(target_os = "linux")]
impl Transport for LinuxSerialTransport {
    type Error = String;

    fn write(&mut self, node: u8, reg: u16, bytes: &[u8]) -> Result<(), TransportError<Self::Error>> {
        use std::io::Write;
        let frame = Self::build_frame(node, reg, bytes)?;
        self.file
            .write_all(&frame)
            .map_err(|e| TransportError::Bus(format!("serial write: {e}")))?;
        let _ = self.file.flush();
        self.read_response(node, reg, &mut [])
    }

    fn read(&mut self, node: u8, reg: u16, out: &mut [u8]) -> Result<(), TransportError<Self::Error>> {
        use std::io::Write;
        let frame = Self::build_frame(node, reg, &[])?;
        self.file
            .write_all(&frame)
            .map_err(|e| TransportError::Bus(format!("serial read request: {e}")))?;
        let _ = self.file.flush();
        self.read_response(node, reg, out)
    }

    fn send_packet(&mut self, packet: &[u8]) -> Result<(), TransportError<Self::Error>> {
        use std::io::Write;
        self.file
            .write_all(packet)
            .map_err(|e| TransportError::Bus(format!("serial raw write: {e}")))?;
        let _ = self.file.flush();
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Linux UART Multibus (envelope channel 2 register protocol)
// ---------------------------------------------------------------------------
#[cfg(target_os = "linux")]
pub struct LinuxUartMultibusTransport {
    bus: bareboot_client::SerialMultibusBus<bareboot_client::SerialBus>,
    last_alert_pending: bool,
}

#[cfg(target_os = "linux")]
impl LinuxUartMultibusTransport {
    pub fn open(port: &str, baud: u32) -> Result<Self, String> {
        let serial = bareboot_client::SerialBus::new(port, baud).map_err(|e| e.to_string())?;
        Ok(Self {
            bus: bareboot_client::SerialMultibusBus::new(serial, 0, baud),
            last_alert_pending: false,
        })
    }

    /// Returns whether the most recent node -> host reply carried `CTRL_ALERT_PENDING` (`0x04`).
    pub fn last_alert_pending(&self) -> bool {
        self.last_alert_pending
    }

    fn exchange(
        &mut self,
        node: u8,
        payload: &[u8],
    ) -> Result<Vec<u8>, TransportError<String>> {
        let resp = self
            .bus
            .exchange_channel(
                bare_commons::multibus_wire::CHANNEL_APP,
                node,
                payload,
                std::time::Duration::from_millis(500),
            )
            .map_err(|e| TransportError::Bus(e.to_string()))?;
        self.last_alert_pending = self.bus.last_alert_pending();
        Ok(resp)
    }
}

#[cfg(target_os = "linux")]
impl Transport for LinuxUartMultibusTransport {
    type Error = String;

    fn write(&mut self, node: u8, reg: u16, bytes: &[u8]) -> Result<(), TransportError<Self::Error>> {
        let mut payload = Vec::with_capacity(2 + bytes.len());
        payload.extend_from_slice(&reg.to_be_bytes());
        payload.extend_from_slice(bytes);
        let resp = self.exchange(node, &payload)?;
        // App-target write ACK: [0]=applied, [1]=rejected.
        if resp.as_slice() == [0u8] {
            Ok(())
        } else {
            Err(TransportError::Protocol("uart-multibus register write rejected"))
        }
    }

    fn read(&mut self, node: u8, reg: u16, out: &mut [u8]) -> Result<(), TransportError<Self::Error>> {
        let payload = reg.to_be_bytes();
        let resp = self.exchange(node, &payload)?;
        // [0xFF] is the app target's rejected-pointer-latch marker.
        if resp.as_slice() == [0xFFu8] && out.len() != 1 {
            return Err(TransportError::Protocol("uart-multibus register read rejected"));
        }
        let n = resp.len().min(out.len());
        out[..n].copy_from_slice(&resp[..n]);
        for b in &mut out[n..] {
            *b = 0;
        }
        Ok(())
    }

    fn send_packet(&mut self, _packet: &[u8]) -> Result<(), TransportError<Self::Error>> {
        Err(TransportError::Protocol(
            "send_packet unsupported on UART Multibus (addressed register writes only)",
        ))
    }
}

// ---------------------------------------------------------------------------
// Linux I2C (`i2c-dev`)
// ---------------------------------------------------------------------------
#[cfg(target_os = "linux")]
pub struct LinuxI2cTransport {
    file: std::fs::File,
    default_addr: u8,
}

#[cfg(target_os = "linux")]
impl LinuxI2cTransport {
    const I2C_SLAVE: libc::c_ulong = 0x0703;

    pub fn open(bus: &str, default_addr: u8) -> Result<Self, String> {
        let file = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .open(bus)
            .map_err(|e| format!("failed to open I2C bus {bus}: {e}"))?;
        let inst = Self { file, default_addr };
        inst.set_slave(default_addr)?;
        Ok(inst)
    }

    fn set_slave(&self, addr: u8) -> Result<(), String> {
        use std::os::unix::io::AsRawFd;
        let target = if addr == 0 { self.default_addr } else { addr };
        let rc = unsafe { libc::ioctl(self.file.as_raw_fd(), Self::I2C_SLAVE as _, target as libc::c_int) };
        if rc < 0 {
            return Err(format!("I2C_SLAVE 0x{target:02X} failed"));
        }
        Ok(())
    }
}

#[cfg(target_os = "linux")]
impl Transport for LinuxI2cTransport {
    type Error = String;

    fn write(&mut self, node: u8, reg: u16, bytes: &[u8]) -> Result<(), TransportError<Self::Error>> {
        use std::io::Write;
        self.set_slave(node).map_err(TransportError::Bus)?;
        let mut buf = Vec::with_capacity(2 + bytes.len());
        buf.extend_from_slice(&reg.to_be_bytes());
        buf.extend_from_slice(bytes);
        self.file
            .write_all(&buf)
            .map_err(|e| TransportError::Bus(format!("I2C write: {e}")))
    }

    fn read(&mut self, node: u8, reg: u16, out: &mut [u8]) -> Result<(), TransportError<Self::Error>> {
        use std::io::{Read, Write};
        self.set_slave(node).map_err(TransportError::Bus)?;
        self.file
            .write_all(&reg.to_be_bytes())
            .map_err(|e| TransportError::Bus(format!("I2C reg pointer write: {e}")))?;
        self.file
            .read_exact(out)
            .map_err(|e| TransportError::Bus(format!("I2C read: {e}")))
    }
}

// ---------------------------------------------------------------------------
// Linux I3C (`/dev/i3c-*` or I2C-compat fallback)
// ---------------------------------------------------------------------------
#[cfg(target_os = "linux")]
pub struct LinuxI3cTransport {
    file: std::fs::File,
    _address: u8,
}

#[cfg(target_os = "linux")]
impl LinuxI3cTransport {
    pub fn open(bus: &str, address: u8) -> Result<Self, String> {
        let file = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .open(bus)
            .map_err(|e| format!("failed to open I3C device {bus}: {e}"))?;
        Ok(Self { file, _address: address })
    }
}

#[cfg(target_os = "linux")]
impl Transport for LinuxI3cTransport {
    type Error = String;

    fn write(&mut self, _node: u8, reg: u16, bytes: &[u8]) -> Result<(), TransportError<Self::Error>> {
        use std::io::Write;
        let mut buf = Vec::with_capacity(2 + bytes.len());
        buf.extend_from_slice(&reg.to_be_bytes());
        buf.extend_from_slice(bytes);
        self.file
            .write_all(&buf)
            .map_err(|e| TransportError::Bus(format!("I3C write: {e}")))
    }

    fn read(&mut self, _node: u8, reg: u16, out: &mut [u8]) -> Result<(), TransportError<Self::Error>> {
        use std::io::{Read, Write};
        self.file
            .write_all(&reg.to_be_bytes())
            .map_err(|e| TransportError::Bus(format!("I3C reg pointer write: {e}")))?;
        self.file
            .read_exact(out)
            .map_err(|e| TransportError::Bus(format!("I3C read: {e}")))
    }
}

// ---------------------------------------------------------------------------
// Linux SocketCAN
// ---------------------------------------------------------------------------
#[cfg(target_os = "linux")]
pub struct LinuxSocketCanTransport {
    fd: std::os::unix::io::RawFd,
}

#[cfg(target_os = "linux")]
impl LinuxSocketCanTransport {
    pub fn open(interface: &str) -> Result<Self, String> {
        use std::ffi::CString;

        let name = CString::new(interface).map_err(|e| e.to_string())?;
        let ifindex = unsafe { libc::if_nametoindex(name.as_ptr()) };
        if ifindex == 0 {
            return Err(format!("unknown CAN interface: {interface}"));
        }

        let fd = unsafe { libc::socket(libc::PF_CAN, libc::SOCK_RAW, libc::CAN_RAW) };
        if fd < 0 {
            return Err("failed to open SocketCAN socket".to_string());
        }

        let mut addr: libc::sockaddr_can = unsafe { std::mem::zeroed() };
        addr.can_family = libc::AF_CAN as u16;
        addr.can_ifindex = ifindex as i32;

        let bind_rc = unsafe {
            libc::bind(
                fd,
                &addr as *const libc::sockaddr_can as *const libc::sockaddr,
                std::mem::size_of::<libc::sockaddr_can>() as libc::socklen_t,
            )
        };
        if bind_rc < 0 {
            unsafe { libc::close(fd) };
            return Err(format!("failed to bind CAN interface {interface}"));
        }

        let tv = libc::timeval { tv_sec: 0, tv_usec: 80_000 };
        unsafe {
            libc::setsockopt(
                fd,
                libc::SOL_SOCKET,
                libc::SO_RCVTIMEO,
                &tv as *const libc::timeval as *const libc::c_void,
                std::mem::size_of::<libc::timeval>() as libc::socklen_t,
            );
        }

        Ok(Self { fd })
    }

    fn write_frame(&self, can_id: u32, data: &[u8]) -> Result<(), TransportError<String>> {
        let mut cf: libc::can_frame = unsafe { std::mem::zeroed() };
        cf.can_id = can_id;
        cf.can_dlc = data.len().min(8) as u8;
        cf.data[..cf.can_dlc as usize].copy_from_slice(&data[..cf.can_dlc as usize]);
        let n = unsafe {
            libc::write(
                self.fd,
                &cf as *const libc::can_frame as *const libc::c_void,
                std::mem::size_of::<libc::can_frame>(),
            )
        };
        if n < 0 {
            return Err(TransportError::Bus("SocketCAN write failed".to_string()));
        }
        Ok(())
    }

    fn read_frame(&self) -> Result<libc::can_frame, TransportError<String>> {
        let mut cf: libc::can_frame = unsafe { std::mem::zeroed() };
        let n = unsafe {
            libc::read(
                self.fd,
                &mut cf as *mut libc::can_frame as *mut libc::c_void,
                std::mem::size_of::<libc::can_frame>(),
            )
        };
        if n < 0 {
            return Err(TransportError::Timeout);
        }
        Ok(cf)
    }
}

#[cfg(target_os = "linux")]
impl Drop for LinuxSocketCanTransport {
    fn drop(&mut self) {
        unsafe { libc::close(self.fd) };
    }
}

/// CAN data ids for a node: `(host -> node, node -> host)`.
///
/// Matches the Katapult / device-side convention shared with
/// `bareboot-framing::can_admin` and `barefoc-multibus::can_target`:
/// `0x100 + (node_id << 1)` for RX and `+ 1` for TX.
#[cfg(target_os = "linux")]
pub fn can_data_ids(node: u8) -> (u32, u32) {
    let base = 0x100 + ((node as u32) << 1);
    (base, base + 1)
}

/// Encode one Dynamixel v2 request packet (`FF FF FD 00 id len instr params crc`).
///
/// Returns the used byte count, or `None` when `out` is too small. The device
/// side parses this with `barefoc_multibus::servo_protocol::StreamingServoParser`.
#[cfg(target_os = "linux")]
pub fn encode_dxl2_request(
    id: u8,
    instruction: u8,
    params: &[u8],
    out: &mut [u8],
) -> Option<usize> {
    let total = 8 + params.len() + 2;
    if out.len() < total {
        return None;
    }
    out[..4].copy_from_slice(&[0xFF, 0xFF, 0xFD, 0x00]);
    out[4] = id;
    out[5..7].copy_from_slice(&((params.len() + 3) as u16).to_le_bytes());
    out[7] = instruction;
    out[8..8 + params.len()].copy_from_slice(params);
    let crc = barefoc_multibus::servo_protocol::calc_dxl2_crc(&out[..8 + params.len()]);
    out[8 + params.len()..total].copy_from_slice(&crc.to_le_bytes());
    Some(total)
}

#[cfg(target_os = "linux")]
impl LinuxSocketCanTransport {
    /// Chunk a byte stream into 8-byte Classic CAN frames on `id`.
    fn send_stream(&self, id: u32, bytes: &[u8]) -> Result<(), TransportError<String>> {
        for chunk in bytes.chunks(8) {
            self.write_frame(id, chunk)?;
        }
        Ok(())
    }

    /// Discard any queued RX frames (stale status packets) without blocking.
    fn drain_rx(&self) {
        loop {
            let mut cf: libc::can_frame = unsafe { std::mem::zeroed() };
            let n = unsafe {
                libc::recv(
                    self.fd,
                    &mut cf as *mut libc::can_frame as *mut libc::c_void,
                    std::mem::size_of::<libc::can_frame>(),
                    libc::MSG_DONTWAIT,
                )
            };
            if n <= 0 {
                break;
            }
        }
    }

    /// Reassemble the node's status reply from CAN frames.
    fn await_status(
        &self,
        node: u8,
    ) -> Result<barefoc_multibus::servo_protocol::ServoPacket<128>, TransportError<String>> {
        let (_, tx_id) = can_data_ids(node);
        let mut parser = barefoc_multibus::servo_protocol::StreamingServoParser::<128>::new();
        loop {
            let cf = self.read_frame()?;
            if (cf.can_id & 0x7FF) != tx_id {
                continue;
            }
            let dlc = (cf.can_dlc as usize).min(cf.data.len());
            for &byte in &cf.data[..dlc] {
                if let Some(packet) = parser.parse_byte(byte) {
                    return Ok(packet);
                }
            }
        }
    }
}

#[cfg(target_os = "linux")]
impl Transport for LinuxSocketCanTransport {
    type Error = String;

    fn write(&mut self, node: u8, reg: u16, bytes: &[u8]) -> Result<(), TransportError<Self::Error>> {
        const MAX_WRITE: usize = 120;
        if bytes.len() > MAX_WRITE {
            return Err(TransportError::BufferTooSmall);
        }
        let mut params = [0u8; 2 + MAX_WRITE];
        params[..2].copy_from_slice(&reg.to_le_bytes());
        params[2..2 + bytes.len()].copy_from_slice(bytes);
        let mut frame = [0u8; 132];
        let n = encode_dxl2_request(
            node,
            barefoc_master::INST_WRITE,
            &params[..2 + bytes.len()],
            &mut frame,
        )
        .ok_or(TransportError::BufferTooSmall)?;
        let (rx_id, _) = can_data_ids(node);
        self.send_stream(rx_id, &frame[..n])?;
        // The device replies with a status packet; drop it so it cannot be
        // mistaken for the next read's response.
        self.drain_rx();
        Ok(())
    }

    fn read(&mut self, node: u8, reg: u16, out: &mut [u8]) -> Result<(), TransportError<Self::Error>> {
        const MAX_READ: usize = 120;
        if out.len() > MAX_READ {
            return Err(TransportError::BufferTooSmall);
        }
        let mut params = [0u8; 4];
        params[..2].copy_from_slice(&reg.to_le_bytes());
        params[2..].copy_from_slice(&(out.len() as u16).to_le_bytes());
        let mut frame = [0u8; 14];
        let n = encode_dxl2_request(node, barefoc_master::INST_READ, &params, &mut frame)
            .ok_or(TransportError::BufferTooSmall)?;
        let (rx_id, _) = can_data_ids(node);
        self.send_stream(rx_id, &frame[..n])?;
        let packet = self.await_status(node)?;
        let reply = packet.params();
        let (error, data) = reply.split_first().unwrap_or((&0, &[]));
        if *error != 0 {
            return Err(TransportError::Protocol("SocketCAN status error"));
        }
        if data.len() < out.len() {
            return Err(TransportError::Protocol("SocketCAN short response"));
        }
        out.copy_from_slice(&data[..out.len()]);
        Ok(())
    }
}

/// Request BareBoot entry on `transport` for `node` via the canonical
/// ControlTable reboot registers.
///
/// Writes `REG_CMD_REBOOT_BOOTLOADER` (`0x0B`) =
/// `CMD_BOOTLOADER_REBOOT` (`0x01`) first — the spelling
/// `barefoc-core` `ControlTable::request_bootloader_reboot` uses — and
/// falls back to `REG_REBOOT_CMD` (`0x122`) = `CMD_REBOOT_BOOTLOADER`
/// (`0xF0`) when the primary write is rejected.
///
/// Upstream: `barefoc-registers` (`REG_CMD_REBOOT_BOOTLOADER`,
/// `REG_REBOOT_CMD`, `CMD_BOOTLOADER_REBOOT`, `CMD_REBOOT_BOOTLOADER`),
/// `barefoc-core/src/control_table/table.rs`.
pub fn enter_bareboot_via<T>(
    transport: &mut T,
    node: u8,
) -> Result<(), TransportError<String>>
where
    T: Transport<Error = String>,
{
    match transport.write(
        node,
        crate::engine::registers::REG_CMD_REBOOT_BOOTLOADER,
        &[barefoc_registers::CMD_BOOTLOADER_REBOOT],
    ) {
        Ok(()) => Ok(()),
        Err(_) => transport.write(
            node,
            crate::engine::registers::REG_REBOOT_CMD,
            &[barefoc_registers::CMD_REBOOT_BOOTLOADER],
        ),
    }
}

/// Run one app -> BareBoot -> app firmware update on an already-open
/// transport: enter BareBoot via `transport`, stream `firmware` through
/// `bareboot_client::run_flash` on the bus built by `make_bus`, and
/// return with `transport` still usable for the reconnect poll.
///
/// `make_bus` receives the same `&mut T` used for the entry write, so a
/// borrowing adapter (see [`BarebootBusRef`]) flashes over the identical
/// OS handle instead of re-opening the device.
///
/// Upstream: `bareBoot/host/bareboot-client/src/flash_runner.rs`
/// (`run_flash`), `barefoc-master/src/transport.rs` (`Transport`).
pub fn run_bareboot_handoff<T, B, P, L>(
    transport: &mut T,
    node: u8,
    firmware: &[u8],
    tries: usize,
    make_bus: impl FnOnce(&mut T) -> B,
    on_progress: P,
    on_log: L,
) -> Result<(), String>
where
    T: Transport<Error = String>,
    B: bareboot_client::HostBus,
    P: FnMut(u8),
    L: FnMut(String),
{
    enter_bareboot_via(transport, node).map_err(|e| format!("enter_bareboot: {e}"))?;
    let bus = make_bus(transport);
    bareboot_client::run_flash(bus, firmware, tries, true, on_progress, on_log)
        .map_err(|e| e.to_string())
}

/// Borrowed [`bareboot_client::HostBus`] adapter over the live
/// [`HardwareTransport`] handle.
///
/// The adapter borrows the transport `run_flash` consumes, so the OS
/// handle (serial `File`, I2C/I3C `File`, or UART-Multibus segment)
/// survives the flash and the caller resumes `barefoc-master` polling
/// on the same handle — no close/reopen or bus re-enumeration.
///
/// SocketCAN returns an explicit unsupported error: BareBoot CAN uses a
/// configured bareboot node id (bareboot-engine default `0x100`), not
/// the app-protocol `0x200 + node` id the shared SocketCAN transport
/// speaks, so reusing that handle with a guessed id would flash the
/// wrong node. Use probe-rs or the `bareboot-client` CLI for CAN.
///
/// Upstream: `bareBoot/host/bareboot-client/src/transport.rs`
/// (`HostBus`), `serial.rs` / `i2c.rs` (`exchange` framing scan).
#[cfg(target_os = "linux")]
pub struct BarebootBusRef<'a> {
    transport: &'a mut HardwareTransport,
    node: u8,
}

#[cfg(target_os = "linux")]
impl<'a> BarebootBusRef<'a> {
    /// Borrow `transport` (bound to app `node`) as a BareBoot host bus.
    pub fn new(transport: &'a mut HardwareTransport, node: u8) -> Self {
        Self { transport, node }
    }
}

/// Exchange one framed BareBoot request/response over a stream `File`,
/// scanning replies with `bareboot_protocol::scan` exactly like
/// `bareboot_client`'s `SerialBus`/`I2cBus` do. `pace_bytes` reproduces
/// the serial bus's per-byte 5 ms pacing for bootloader UARTs.
#[cfg(target_os = "linux")]
fn exchange_stream(
    file: &mut std::fs::File,
    frame: &[u8],
    timeout: std::time::Duration,
    pace_bytes: bool,
) -> Result<Vec<u8>, bareboot_client::HostError> {
    use std::io::{Read, Write};
    if pace_bytes {
        for &byte in frame {
            file.write_all(&[byte])
                .map_err(|e| bareboot_client::HostError(format!("shared serial write: {e}")))?;
            file.flush()
                .map_err(|e| bareboot_client::HostError(format!("shared serial flush: {e}")))?;
            std::thread::sleep(std::time::Duration::from_micros(5000));
        }
    } else {
        file.write_all(frame)
            .map_err(|e| bareboot_client::HostError(format!("shared bus write: {e}")))?;
        file.flush()
            .map_err(|e| bareboot_client::HostError(format!("shared bus flush: {e}")))?;
    }

    let start = std::time::Instant::now();
    let mut rx_buf = Vec::new();
    while start.elapsed() < timeout {
        let mut tmp = [0u8; 256];
        match file.read(&mut tmp) {
            Ok(0) => {
                if rx_buf.is_empty() {
                    continue;
                }
                break;
            }
            Ok(n) => {
                rx_buf.extend_from_slice(&tmp[..n]);
                match bareboot_protocol::scan(&rx_buf) {
                    bareboot_protocol::FrameParse::Complete { frame_len, .. } => {
                        return Ok(rx_buf[..frame_len].to_vec());
                    }
                    bareboot_protocol::FrameParse::Invalid { drop } => {
                        if drop > 0 && drop <= rx_buf.len() {
                            rx_buf.drain(..drop);
                        } else {
                            rx_buf.clear();
                        }
                    }
                    bareboot_protocol::FrameParse::NeedMore => {}
                }
            }
            Err(_) => {
                if rx_buf.is_empty() {
                    continue;
                }
                break;
            }
        }
    }
    Err(bareboot_client::HostError(
        "shared-handle bareboot response timeout".to_string(),
    ))
}

#[cfg(target_os = "linux")]
impl bareboot_client::HostBus for BarebootBusRef<'_> {
    fn exchange(
        &mut self,
        frame: &[u8],
        timeout: std::time::Duration,
    ) -> Result<Vec<u8>, bareboot_client::HostError> {
        match &mut *self.transport {
            HardwareTransport::Passthrough(pt) => {
                bareboot_client::HostBus::exchange(&mut pt.bus, frame, timeout)
            }
            HardwareTransport::Serial(t) => exchange_stream(&mut t.file, frame, timeout, true),
            HardwareTransport::UartMultibus(t) => t.bus.exchange(frame, timeout),
            HardwareTransport::I2c(t) => {
                t.set_slave(self.node)
                    .map_err(bareboot_client::HostError)?;
                exchange_stream(&mut t.file, frame, timeout, false)
            }
            HardwareTransport::I3c(t) => exchange_stream(&mut t.file, frame, timeout, false),
            HardwareTransport::Can(_) => Err(bareboot_client::HostError(
                "SocketCAN bareboot handoff on the shared app handle is unsupported: \
                 BareBoot CAN uses a configured bareboot node id, not the app \
                 0x200+node id; use probe-rs or the bareboot-client CLI"
                    .to_string(),
            )),
        }
    }
}

/// Non-Linux stub: no physical handle exists to share, so the handoff
/// bus always errors. Keeps [`SharedHostTransport::flash_via_bareboot`]
/// compiling on wasm/macOS hosts where only simulated transports run.
#[cfg(not(target_os = "linux"))]
pub struct BarebootBusRef<'a> {
    transport: &'a mut HardwareTransport,
    node: u8,
}

#[cfg(not(target_os = "linux"))]
impl<'a> BarebootBusRef<'a> {
    /// Borrow `transport` (bound to app `node`) as a BareBoot host bus.
    pub fn new(transport: &'a mut HardwareTransport, node: u8) -> Self {
        Self { transport, node }
    }
}

#[cfg(not(target_os = "linux"))]
impl bareboot_client::HostBus for BarebootBusRef<'_> {
    fn exchange(
        &mut self,
        _frame: &[u8],
        _timeout: std::time::Duration,
    ) -> Result<Vec<u8>, bareboot_client::HostError> {
        let _ = (&self.transport, self.node);
        Err(bareboot_client::HostError(
            "shared bareboot handoff requires a Linux physical transport".to_string(),
        ))
    }
}

/// Owned wrapper marking a [`HardwareTransport`] as the single handle
/// shared between `barefoc-master` polling and `bareboot-client`
/// flashing across an app -> bootloader -> app update.
///
/// Upstream: `bareBoot/host/bareboot-client/src/flash_runner.rs`
/// (`run_flash`), `barefoc-master/src/client.rs` (`ControlTableClient`).
pub struct SharedHostTransport {
    inner: HardwareTransport,
}

impl SharedHostTransport {
    /// Wrap an already-opened transport as the shared handoff handle.
    pub fn new(inner: HardwareTransport) -> Self {
        Self { inner }
    }

    /// Borrow the wrapped transport for `barefoc-master` register access.
    pub fn transport_mut(&mut self) -> &mut HardwareTransport {
        &mut self.inner
    }

    /// Consume the wrapper and return the (still open) transport.
    pub fn into_inner(self) -> HardwareTransport {
        self.inner
    }

    /// Flash `firmware` through BareBoot on this same handle: enter
    /// BareBoot on `node`, stream the image via
    /// [`BarebootBusRef`], and leave the handle open for the caller's
    /// reconnect poll.
    pub fn flash_via_bareboot<P, L>(
        &mut self,
        node: u8,
        firmware: &[u8],
        tries: usize,
        on_progress: P,
        on_log: L,
    ) -> Result<(), String>
    where
        P: FnMut(u8),
        L: FnMut(String),
    {
        // Borrowed adapter: `run_flash` consumes the adapter, so the
        // borrow ends before the caller resumes app polling on `inner`.
        enter_bareboot_via(&mut self.inner, node).map_err(|e| format!("enter_bareboot: {e}"))?;
        let bus = BarebootBusRef::new(&mut self.inner, node);
        bareboot_client::run_flash(bus, firmware, tries, true, on_progress, on_log)
            .map_err(|e| e.to_string())
    }
}

// ---------------------------------------------------------------------------
// Cross-platform BareBoot Passthrough Bridge (USB-to-I2C / UDP-to-I2C)
// ---------------------------------------------------------------------------
#[derive(Debug, Clone, Copy, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct MagSlotReading {
    pub bx_mt: f32,
    pub by_mt: f32,
    pub bz_mt: f32,
    pub norm_mt: f32,
    pub active: bool,
}

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BoardSensorRow {
    pub addr: u8,
    pub board_name: String,
    pub joint_names: [String; 4],
    pub sensor_map: Option<[u8; 4]>,
    pub mag_slots: [MagSlotReading; 4],
    pub active_sensor_count: u8,
}

#[cfg(not(target_arch = "wasm32"))]
pub struct PassthroughTransport {
    bus: bareboot_client::PassthroughBus,
    bus_id: u8,
    default_addr: u8,
    last_addr: Option<u8>,
    endpoint: String,
    supported_buses: u32,
    bus_modes: Vec<(u8, bareboot_passthrough::BusMode)>,
}

#[cfg(not(target_arch = "wasm32"))]
// SAFETY: `PassthroughTransport` has exclusive ownership of its underlying
// `PassthroughBus` / `DynStream` byte stream and uses no thread-local state
// or interior mutability, so transferring ownership across threads (e.g.
// behind a `Mutex`) is sound.
unsafe impl Send for PassthroughTransport {}

#[cfg(not(target_arch = "wasm32"))]
impl PassthroughTransport {
    /// Opens a `bareboot-passthrough` bridge endpoint (e.g. `/dev/ttyACM1`,
    /// `serial:///dev/ttyACM1`, or `udp://10.42.0.2:7779`) and enters passthrough mode.
    pub fn open(endpoint: &str, bus_id: u8, default_addr: u8) -> Result<Self, String> {
        let mut bus = bareboot_client::open_passthrough(endpoint, std::time::Duration::from_millis(500))
            .map_err(|e| format!("failed to open passthrough {endpoint}: {e}"))?;
        if !bus.session().is_entered() {
            bus.enter()
                .map_err(|e| format!("passthrough enter failed on {endpoint}: {e}"))?;
        }
        bus.set_bus_id(bus_id);

        // Best-effort bump watchdog for higher-jitter UDP links (ignored on legacy bridges).
        if endpoint.starts_with("udp://") {
            let _ = bus.session_mut().write_regs(
                bareboot_passthrough::BUS_LOCAL,
                0,
                bareboot_passthrough::LOCAL_REG_WATCHDOG_TIMEOUT_MS,
                &1000u16.to_le_bytes(),
            );
        }

        // Discover bridge capabilities & explicit BusDescriptor manifest in one OP_GET_INFO packet.
        let (supported_buses, bus_modes) = bus
            .session_mut()
            .get_manifest()
            .map(|(info, descs)| {
                let modes = descs.into_iter().map(|d| (d.bus_id, d.mode)).collect();
                (info.supported_buses, modes)
            })
            .unwrap_or((0, Vec::new()));

        Ok(Self {
            bus,
            bus_id,
            default_addr,
            last_addr: None,
            endpoint: endpoint.to_string(),
            supported_buses,
            bus_modes,
        })
    }

    /// Returns the endpoint string (e.g. `/dev/ttyACM1`).
    pub fn endpoint(&self) -> &str {
        &self.endpoint
    }

    /// Returns the active downstream bus ID (`0x00..=0x0F` I2C, `0x10..=0x1F` UART).
    pub fn bus_id(&self) -> u8 {
        self.bus_id
    }

    /// Updates the active downstream bus ID for subsequent reads/writes.
    pub fn set_bus_id(&mut self, bus_id: u8) {
        self.bus_id = bus_id;
        self.bus.set_bus_id(bus_id);
        self.last_addr = None;
    }

    /// Returns the bitmask of buses reported by `OP_GET_INFO` (0 if unsupported).
    pub fn supported_buses(&self) -> u32 {
        self.supported_buses
    }

    /// Returns discovered `(bus_id, BusMode)` pairs from the v2 `OP_GET_INFO` manifest.
    pub fn bus_modes(&self) -> &[(u8, bareboot_passthrough::BusMode)] {
        &self.bus_modes
    }

    /// Configures the downstream baud rate for `bus_id` via `OP_SET_BUS_CONFIG`.
    pub fn set_bus_baud(&mut self, bus_id: u8, baud: u32) -> Result<(), String> {
        self.bus
            .session_mut()
            .configure_bus(bus_id, baud, 0)
            .map_err(|e| format!("configure bus 0x{bus_id:02X} baud {baud} failed: {e}"))
    }

    /// Returns the default 7-bit I2C node address.
    pub fn default_addr(&self) -> u8 {
        self.default_addr
    }

    /// Updates the default 7-bit I2C node address used when `node == 0`.
    pub fn set_default_addr(&mut self, addr: u8) {
        if addr != 0 {
            self.default_addr = addr;
        }
    }

    /// Scans the selected downstream bus using a single `OP_SCAN_BUS` frame and
    /// returns all responding 7-bit I2C addresses.
    pub fn scan_bus(&mut self, bus_id: u8) -> Result<Vec<u8>, String> {
        if bareboot_passthrough::bus_kind(bus_id) != bareboot_passthrough::BusKind::I2c {
            return Err(format!(
                "bus 0x{bus_id:02X} is not an I2C bus; OP_SCAN_BUS only supports I2C (0x00..=0x0F)"
            ));
        }
        let mask = match self.bus.session_mut().scan_bus(bus_id) {
            Ok(m) => m,
            Err(bareboot_passthrough::SessionError::Status(
                bareboot_passthrough::StatusCode::SessionExpired,
            )) => {
                self.bus
                    .enter()
                    .map_err(|e| format!("passthrough re-enter failed: {e}"))?;
                self.bus
                    .session_mut()
                    .scan_bus(bus_id)
                    .map_err(|e| format!("passthrough scan_bus({bus_id}) failed: {e}"))?
            }
            Err(e) => return Err(format!("passthrough scan_bus({bus_id}) failed: {e}")),
        };
        let mut addrs = Vec::new();
        for addr in 0x08u8..=0x77 {
            if mask.contains(addr) {
                addrs.push(addr);
            }
        }
        Ok(addrs)
    }

    /// Scans `bus_id` and reads board name, joint names, `REG_SENSOR_MAP`, and
    /// 3D Hall magnetometer slots (`S0..S3`) for every responding servo node.
    pub fn scan_board_sensors(&mut self, bus_id: u8) -> Result<Vec<BoardSensorRow>, String> {
        let addrs = self.scan_bus(bus_id)?;
        let prev_bus = self.bus_id;
        self.bus_id = bus_id;
        let mut rows = Vec::with_capacity(addrs.len());
        for addr in addrs {
            let mut name_buf = [0u8; 16];
            let board_name = if self.read(addr, 0x0328, &mut name_buf).is_ok() {
                let end = name_buf.iter().position(|&b| b == 0).unwrap_or(name_buf.len());
                String::from_utf8_lossy(&name_buf[..end]).trim().to_string()
            } else {
                String::new()
            };

            let mut joint_names = [String::new(), String::new(), String::new(), String::new()];
            for (i, reg) in [0x0338u16, 0x0344, 0x0350, 0x035C].into_iter().enumerate() {
                let mut jb = [0u8; 12];
                if self.read(addr, reg, &mut jb).is_ok() {
                    let end = jb.iter().position(|&b| b == 0).unwrap_or(jb.len());
                    joint_names[i] = String::from_utf8_lossy(&jb[..end]).trim().to_string();
                }
            }

            let mut smap = [0u8; 4];
            let sensor_map = if self.read(addr, 0x0378, &mut smap).is_ok() {
                Some(smap)
            } else {
                None
            };

            let mut mag_slots = [MagSlotReading::default(); 4];
            let mut active_sensor_count = 0u8;
            for (i, reg) in [0x0380u16, 0x0390, 0x03A0, 0x03B0].into_iter().enumerate() {
                let mut mb = [0u8; 16];
                if self.read(addr, reg, &mut mb).is_ok() {
                    let bx = f32::from_le_bytes([mb[0], mb[1], mb[2], mb[3]]);
                    let by = f32::from_le_bytes([mb[4], mb[5], mb[6], mb[7]]);
                    let bz = f32::from_le_bytes([mb[8], mb[9], mb[10], mb[11]]);
                    let norm_mt = f32::from_le_bytes([mb[12], mb[13], mb[14], mb[15]]);
                    let active = norm_mt.is_finite() && norm_mt > 0.001 && norm_mt < 10_000.0;
                    if active {
                        active_sensor_count += 1;
                    }
                    mag_slots[i] = MagSlotReading {
                        bx_mt: bx,
                        by_mt: by,
                        bz_mt: bz,
                        norm_mt,
                        active,
                    };
                }
            }

            rows.push(BoardSensorRow {
                addr,
                board_name,
                joint_names,
                sensor_map,
                mag_slots,
                active_sensor_count,
            });
        }
        self.bus_id = prev_bus;
        Ok(rows)
    }

    /// Returns bridge capability info via `OP_GET_INFO`.
    pub fn get_info(&mut self) -> Result<bareboot_passthrough::DeviceInfo, String> {
        self.bus
            .session_mut()
            .get_info()
            .map_err(|e| format!("passthrough get_info failed: {e}"))
    }

    /// Cleanly leaves passthrough mode.
    pub fn exit(&mut self) -> Result<(), String> {
        self.bus
            .exit()
            .map_err(|e| format!("passthrough exit failed: {e}"))
    }

    /// Keepalive ping to prevent the 500 ms bridge watchdog from expiring.
    pub fn keepalive(&mut self) -> Result<(), String> {
        self.bus
            .session_mut()
            .keepalive()
            .map_err(|e| format!("passthrough keepalive failed: {e}"))
    }

    fn resolve_addr(&self, node: u8) -> u8 {
        resolve_passthrough_addr(self.default_addr, node)
    }

    fn prepare_target(&mut self, node: u8) -> u8 {
        let addr = self.resolve_addr(node);
        if let Some(prev) = self.last_addr {
            if prev != addr {
                // Brief settle window when switching downstream I2C target addresses
                // through the passthrough bridge to avoid back-to-back collisions.
                std::thread::sleep(std::time::Duration::from_millis(2));
            }
        }
        self.last_addr = Some(addr);
        addr
    }
}

/// Resolves the target 7-bit I2C address for a passthrough request.
/// Explicit non-zero `node` always overrides `default_addr`.
pub(crate) fn resolve_passthrough_addr(default_addr: u8, node: u8) -> u8 {
    if node == 0 {
        default_addr
    } else {
        node
    }
}

#[cfg(not(target_arch = "wasm32"))]
impl Drop for PassthroughTransport {
    fn drop(&mut self) {
        let _ = self.bus.exit();
    }
}

#[cfg(not(target_arch = "wasm32"))]
impl Transport for PassthroughTransport {
    type Error = String;

    fn write(&mut self, node: u8, reg: u16, bytes: &[u8]) -> Result<(), TransportError<Self::Error>> {
        let addr = self.prepare_target(node);
        let max_chunk = bareboot_passthrough::PT_MAX_PAYLOAD;
        let mut offset = 0usize;
        while offset < bytes.len() || (bytes.is_empty() && offset == 0) {
            let end = (offset + max_chunk).min(bytes.len());
            let chunk = &bytes[offset..end];
            let reg_off = reg.wrapping_add(offset as u16);
            match self.bus.session_mut().write_regs(self.bus_id, addr, reg_off, chunk) {
                Ok(()) => {}
                Err(bareboot_passthrough::SessionError::Status(
                    bareboot_passthrough::StatusCode::SessionExpired,
                )) => {
                    self.bus
                        .enter()
                        .map_err(|e| TransportError::Bus(format!("passthrough re-enter: {e}")))?;
                    self.bus
                        .session_mut()
                        .write_regs(self.bus_id, addr, reg_off, chunk)
                        .map_err(|e| TransportError::Bus(format!("passthrough write 0x{reg_off:04X}: {e}")))?;
                }
                Err(e) => {
                    return Err(TransportError::Bus(format!(
                        "passthrough write node=0x{addr:02X} reg=0x{reg_off:04X}: {e}"
                    )));
                }
            }
            if bytes.is_empty() {
                break;
            }
            offset = end;
        }
        Ok(())
    }

    fn read(&mut self, node: u8, reg: u16, out: &mut [u8]) -> Result<(), TransportError<Self::Error>> {
        let addr = self.prepare_target(node);
        let max_chunk = bareboot_passthrough::PT_MAX_PAYLOAD;
        let mut offset = 0usize;
        while offset < out.len() {
            let end = (offset + max_chunk).min(out.len());
            let chunk = &mut out[offset..end];
            let reg_off = reg.wrapping_add(offset as u16);
            let n = match self.bus.session_mut().read_regs(self.bus_id, addr, reg_off, chunk) {
                Ok(n) => n,
                Err(bareboot_passthrough::SessionError::Status(
                    bareboot_passthrough::StatusCode::SessionExpired,
                )) => {
                    self.bus
                        .enter()
                        .map_err(|e| TransportError::Bus(format!("passthrough re-enter: {e}")))?;
                    self.bus
                        .session_mut()
                        .read_regs(self.bus_id, addr, reg_off, chunk)
                        .map_err(|e| TransportError::Bus(format!("passthrough read 0x{reg_off:04X}: {e}")))?
                }
                Err(e) => {
                    return Err(TransportError::Bus(format!(
                        "passthrough read node=0x{addr:02X} reg=0x{reg_off:04X}: {e}"
                    )));
                }
            };
            if n < chunk.len() {
                return Err(TransportError::Protocol("passthrough short read response"));
            }
            offset = end;
        }
        Ok(())
    }
}

/// Probes a `bareboot-passthrough` endpoint once and returns the responding I2C
/// addresses on `bus_id` (cleanly exiting passthrough afterwards).
#[cfg(not(target_arch = "wasm32"))]
pub fn scan_passthrough_bus(endpoint: &str, bus_id: u8) -> Result<Vec<u8>, String> {
    let mut t = PassthroughTransport::open(endpoint, bus_id, 0x20)?;
    let addrs = t.scan_bus(bus_id)?;
    let _ = t.exit();
    Ok(addrs)
}

/// Unified physical bus transport wrapper implementing `barefoc_master::Transport`.
pub enum HardwareTransport {
    #[cfg(not(target_arch = "wasm32"))]
    Passthrough(PassthroughTransport),
    #[cfg(target_os = "linux")]
    Serial(LinuxSerialTransport),
    #[cfg(target_os = "linux")]
    I2c(LinuxI2cTransport),
    #[cfg(target_os = "linux")]
    I3c(LinuxI3cTransport),
    #[cfg(target_os = "linux")]
    Can(LinuxSocketCanTransport),
    #[cfg(target_os = "linux")]
    UartMultibus(LinuxUartMultibusTransport),
    #[cfg(not(target_os = "linux"))]
    Unsupported,
}

impl Transport for HardwareTransport {
    type Error = String;

    fn write(&mut self, node: u8, reg: u16, bytes: &[u8]) -> Result<(), TransportError<Self::Error>> {
        match self {
            #[cfg(not(target_arch = "wasm32"))]
            Self::Passthrough(t) => t.write(node, reg, bytes),
            #[cfg(target_os = "linux")]
            Self::Serial(t) => t.write(node, reg, bytes),
            #[cfg(target_os = "linux")]
            Self::I2c(t) => t.write(node, reg, bytes),
            #[cfg(target_os = "linux")]
            Self::I3c(t) => t.write(node, reg, bytes),
            #[cfg(target_os = "linux")]
            Self::Can(t) => t.write(node, reg, bytes),
            #[cfg(target_os = "linux")]
            Self::UartMultibus(t) => t.write(node, reg, bytes),
            #[cfg(not(target_os = "linux"))]
            Self::Unsupported => {
                let _ = (node, reg, bytes);
                Err(TransportError::Protocol("hardware transport unavailable on this target"))
            }
        }
    }

    fn read(&mut self, node: u8, reg: u16, out: &mut [u8]) -> Result<(), TransportError<Self::Error>> {
        match self {
            #[cfg(not(target_arch = "wasm32"))]
            Self::Passthrough(t) => t.read(node, reg, out),
            #[cfg(target_os = "linux")]
            Self::Serial(t) => t.read(node, reg, out),
            #[cfg(target_os = "linux")]
            Self::I2c(t) => t.read(node, reg, out),
            #[cfg(target_os = "linux")]
            Self::I3c(t) => t.read(node, reg, out),
            #[cfg(target_os = "linux")]
            Self::Can(t) => t.read(node, reg, out),
            #[cfg(target_os = "linux")]
            Self::UartMultibus(t) => t.read(node, reg, out),
            #[cfg(not(target_os = "linux"))]
            Self::Unsupported => {
                let _ = (node, reg, out);
                Err(TransportError::Protocol("hardware transport unavailable on this target"))
            }
        }
    }

    fn send_packet(&mut self, packet: &[u8]) -> Result<(), TransportError<Self::Error>> {
        match self {
            #[cfg(not(target_arch = "wasm32"))]
            Self::Passthrough(t) => t.send_packet(packet),
            #[cfg(target_os = "linux")]
            Self::Serial(t) => t.send_packet(packet),
            #[cfg(target_os = "linux")]
            Self::I2c(t) => t.send_packet(packet),
            #[cfg(target_os = "linux")]
            Self::I3c(t) => t.send_packet(packet),
            #[cfg(target_os = "linux")]
            Self::Can(t) => t.send_packet(packet),
            #[cfg(target_os = "linux")]
            Self::UartMultibus(t) => t.send_packet(packet),
            #[cfg(not(target_os = "linux"))]
            Self::Unsupported => {
                let _ = packet;
                Err(TransportError::Protocol("hardware transport unavailable on this target"))
            }
        }
    }
}

#[cfg(test)]
mod handoff_tests {
    use super::*;
    use std::cell::RefCell;
    use std::collections::HashMap;
    use std::rc::Rc;

    type Events = Rc<RefCell<Vec<String>>>;

    /// In-memory `barefoc_master::Transport` recording every transaction
    /// into a shared event log so tests can assert cross-transport ordering.
    struct MockTransport {
        regs: HashMap<u16, Vec<u8>>,
        events: Events,
        fail_first_write: bool,
    }

    impl MockTransport {
        fn new(events: Events) -> Self {
            Self {
                regs: HashMap::new(),
                events,
                fail_first_write: false,
            }
        }
    }

    impl Transport for MockTransport {
        type Error = String;

        fn write(
            &mut self,
            _node: u8,
            reg: u16,
            bytes: &[u8],
        ) -> Result<(), TransportError<Self::Error>> {
            self.events
                .borrow_mut()
                .push(format!("app write reg=0x{reg:03X} bytes={bytes:?}"));
            if self.fail_first_write {
                self.fail_first_write = false;
                return Err(TransportError::Bus("mock nack".to_string()));
            }
            self.regs.insert(reg, bytes.to_vec());
            Ok(())
        }

        fn read(
            &mut self,
            _node: u8,
            reg: u16,
            out: &mut [u8],
        ) -> Result<(), TransportError<Self::Error>> {
            self.events
                .borrow_mut()
                .push(format!("app read reg=0x{reg:03X}"));
            if let Some(stored) = self.regs.get(&reg) {
                let n = stored.len().min(out.len());
                out[..n].copy_from_slice(&stored[..n]);
            }
            Ok(())
        }
    }

    /// `bareboot_client::HostBus` over the simulated in-memory bootloader,
    /// logging every exchange into the same event log as the app transport.
    struct MockBus {
        events: Events,
        inner: bareboot_client::InMemoryBus,
    }

    impl bareboot_client::HostBus for MockBus {
        fn exchange(
            &mut self,
            frame: &[u8],
            timeout: std::time::Duration,
        ) -> Result<Vec<u8>, bareboot_client::HostError> {
            self.events
                .borrow_mut()
                .push(format!("flash exchange len={}", frame.len()));
            self.inner.exchange(frame, timeout)
        }
    }

    #[test]
    fn passthrough_resolve_addr_prefers_explicit_node() {
        assert_eq!(resolve_passthrough_addr(0x26, 0x23), 0x23);
        assert_eq!(resolve_passthrough_addr(0x26, 0x26), 0x26);
        assert_eq!(resolve_passthrough_addr(0x26, 0), 0x26);
        assert_eq!(resolve_passthrough_addr(0x23, 0x26), 0x26);
    }

    #[test]
    fn normalize_udp_endpoint_handles_defaults_and_ports() {
        assert_eq!(
            normalize_udp_passthrough_endpoint(""),
            DEFAULT_WIFI_PASSTHROUGH_ENDPOINT
        );
        assert_eq!(
            normalize_udp_passthrough_endpoint("  10.0.0.42 "),
            "udp://10.0.0.42:7779"
        );
        assert_eq!(
            normalize_udp_passthrough_endpoint("10.0.0.42:9001"),
            "udp://10.0.0.42:9001"
        );
        assert_eq!(
            normalize_udp_passthrough_endpoint("UDP://192.168.1.5:7780"),
            "udp://192.168.1.5:7780"
        );
        assert_eq!(AdapterKind::all().len(), 6);
        assert_eq!(AdapterKind::WifiUdp.transport_id(), 6);
    }

    #[test]
    fn handoff_enters_bareboot_flashes_and_reconnects_on_same_transport() {
        let events: Events = Rc::new(RefCell::new(Vec::new()));
        let mut transport = MockTransport::new(events.clone());
        // 128-byte image -> two 64-byte blocks on the simulated bootloader.
        let firmware = vec![0xAAu8; 128];

        run_bareboot_handoff(
            &mut transport,
            7,
            &firmware,
            5,
            |_t: &mut MockTransport| MockBus {
                events: events.clone(),
                inner: bareboot_client::InMemoryBus::new_simulated(),
            },
            |_| {},
            |_| {},
        )
        .expect("handoff flash should succeed on the simulated bootloader");

        // Reconnect poll on the *same* transport instance after flashing.
        let mut model = [0u8; 2];
        transport
            .read(7, crate::engine::registers::REG_CMD_REBOOT_BOOTLOADER, &mut model)
            .unwrap();
        assert_eq!(model[0], barefoc_registers::CMD_BOOTLOADER_REBOOT);

        let log = events.borrow();
        // 1. Entry write happens before any flash traffic.
        assert!(
            log[0].contains("app write reg=0x00B"),
            "first event must be the bootloader entry write, got: {}",
            log[0]
        );
        assert!(log[0].contains("[1]"), "entry value 0x01, got: {}", log[0]);
        let first_flash = log
            .iter()
            .position(|e| e.starts_with("flash exchange"))
            .expect("flash exchanges recorded");
        assert!(first_flash > 0, "entry precedes flash traffic");
        // 2. Reconnect read is last, on the same mock transport.
        assert_eq!(
            log.last().unwrap(),
            "app read reg=0x00B",
            "reconnect poll must reuse the same transport, log: {log:?}"
        );
    }

    #[test]
    fn enter_bareboot_falls_back_to_reboot_cmd_register() {
        let events: Events = Rc::new(RefCell::new(Vec::new()));
        let mut transport = MockTransport::new(events);
        transport.fail_first_write = true;

        enter_bareboot_via(&mut transport, 3).expect("fallback entry write succeeds");
        assert_eq!(
            transport.regs.get(&crate::engine::registers::REG_REBOOT_CMD),
            Some(&vec![barefoc_registers::CMD_REBOOT_BOOTLOADER]),
            "0x122 fallback must carry value 0xF0"
        );
    }

    #[test]
    fn handoff_failure_still_leaves_transport_usable() {
        let events: Events = Rc::new(RefCell::new(Vec::new()));
        let mut transport = MockTransport::new(events.clone());
        let firmware = vec![0x55u8; 64];

        let result = run_bareboot_handoff(
            &mut transport,
            1,
            &firmware,
            2,
            |_t: &mut MockTransport| MockBus {
                events: events.clone(),
                // No auto-respond and no queued replies: CONNECT times out.
                inner: bareboot_client::InMemoryBus::new(),
            },
            |_| {},
            |_| {},
        );
        let err = result.expect_err("unresponsive bootloader must fail the handoff");
        assert!(err.contains("connect"), "error names connect: {err}");

        // The app transport handle is still alive and readable afterwards.
        let mut buf = [0u8; 1];
        transport
            .read(1, crate::engine::registers::REG_CMD_REBOOT_BOOTLOADER, &mut buf)
            .unwrap();
        assert_eq!(buf[0], barefoc_registers::CMD_BOOTLOADER_REBOOT);
    }
}

#[cfg(all(test, target_os = "linux"))]
mod can_framing_tests {
    use super::*;
    use barefoc_multibus::servo_protocol::{
        StreamingServoParser, INST_READ, INST_WRITE,
    };

    #[test]
    fn data_ids_match_katapult_convention() {
        assert_eq!(can_data_ids(0x40), (0x180, 0x181));
        assert_eq!(can_data_ids(0x00), (0x100, 0x101));
        assert_eq!(can_data_ids(0x7F), (0x1FE, 0x1FF));
    }

    #[test]
    fn encoded_request_round_trips_through_device_parser() {
        let mut frame = [0u8; 32];
        let n = encode_dxl2_request(0x40, INST_WRITE, &[0x08, 0x00, 1, 2, 3], &mut frame).unwrap();
        let mut parser = StreamingServoParser::<64>::new();
        let mut packet = None;
        for &b in &frame[..n] {
            packet = packet.or_else(|| parser.parse_byte(b));
        }
        let packet = packet.expect("device parser accepts host request");
        assert_eq!(packet.id, 0x40);
        assert_eq!(packet.instruction, INST_WRITE);
        assert_eq!(packet.params(), &[0x08, 0x00, 1, 2, 3]);
    }

    #[test]
    fn read_request_carries_address_and_length() {
        let mut frame = [0u8; 32];
        let params = [0x08u8, 0x00, 0x04, 0x00];
        let n = encode_dxl2_request(0x41, INST_READ, &params, &mut frame).unwrap();
        let mut parser = StreamingServoParser::<64>::new();
        let mut packet = None;
        for &b in &frame[..n] {
            packet = packet.or_else(|| parser.parse_byte(b));
        }
        let packet = packet.expect("device parser accepts read request");
        assert_eq!(packet.id, 0x41);
        assert_eq!(packet.instruction, INST_READ);
        assert_eq!(packet.params(), &params);
    }

    #[test]
    fn short_output_buffer_is_rejected() {
        let mut tiny = [0u8; 4];
        assert!(encode_dxl2_request(0x40, INST_WRITE, &[0; 8], &mut tiny).is_none());
    }

    #[test]
    fn filters_internal_host_i2c_adapters_and_keeps_usb_i2c() {
        assert!(!is_external_i2c_adapter_name("Synopsys DesignWare I2C adapter"));
        assert!(!is_external_i2c_adapter_name("i915 gmbus dpa"));
        assert!(!is_external_i2c_adapter_name("i915 gmbus tc6"));
        assert!(!is_external_i2c_adapter_name("AUX A/DDI A/PHY A"));
        assert!(!is_external_i2c_adapter_name("AUX USBC1/DDI TC1/PHY TC1"));
        assert!(!is_external_i2c_adapter_name("NVIDIA i2c adapter 1 at 1:00.0"));
        assert!(!is_external_i2c_adapter_name("SMBus I801 adapter at 0000:00:1f.4"));

        assert!(is_external_i2c_adapter_name("i2c-ch341-usb at bus 001 device 004"));
        assert!(is_external_i2c_adapter_name("i2c-tiny-usb at bus 001 device 005"));
        assert!(is_external_i2c_adapter_name("CP2112 SMBus Bridge on hidraw2"));
        assert!(is_external_i2c_adapter_name("MCP2221 I2C interface"));
        assert!(is_external_i2c_adapter_name("FTDI FT232H I2C"));
    }
}
