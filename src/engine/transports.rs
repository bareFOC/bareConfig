//! Host-side `barefoc_master::Transport` adapters and OS adapter/probe auto-detection.
//!
//! Supports Linux Serial (`/dev/ttyACM*`, `/dev/ttyUSB*`), Linux I2C (`/dev/i2c-*`),
//! Linux I3C (`/dev/i3c-*`), Linux SocketCAN (`can*`), and `probe-rs` SWD probe
//! discovery.

#[cfg(not(target_arch = "wasm32"))]
use std::process::Command;

use barefoc_master::{Transport, TransportError};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AdapterKind {
    Serial,
    I2c,
    I3c,
    Can,
    ProbeRs,
}

impl AdapterKind {
    pub const fn all() -> [AdapterKind; 5] {
        [
            AdapterKind::Serial,
            AdapterKind::I2c,
            AdapterKind::I3c,
            AdapterKind::Can,
            AdapterKind::ProbeRs,
        ]
    }

    pub const fn title(self) -> &'static str {
        match self {
            AdapterKind::Serial => "USB Serial (UART)",
            AdapterKind::I2c => "I2C Bus",
            AdapterKind::I3c => "I3C Bus",
            AdapterKind::Can => "SocketCAN",
            AdapterKind::ProbeRs => "SWD Debug Probe",
        }
    }

    pub const fn subtitle(self) -> &'static str {
        match self {
            AdapterKind::Serial => "USB CDC-ACM, FTDI, CP210x, CH340 & WebSerial",
            AdapterKind::I2c => "Linux /dev/i2c-* bus controller (BareBoot & BareFOC)",
            AdapterKind::I3c => "Linux /dev/i3c-* bus controller (1–12.5 MHz)",
            AdapterKind::Can => "Linux SocketCAN (can0 / vcan0) FDCAN & Classic CAN",
            AdapterKind::ProbeRs => "ST-Link, Raspberry Pi Debugprobe, WCH-Link (probe-rs)",
        }
    }

    pub const fn transport_id(self) -> usize {
        match self {
            AdapterKind::Serial => 1,
            AdapterKind::I2c => 2,
            AdapterKind::I3c => 3,
            AdapterKind::Can => 4,
            AdapterKind::ProbeRs => 5,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DetectedAdapter {
    pub kind: AdapterKind,
    pub label: String,
    pub path_or_id: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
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

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TransportProbeEntry {
    pub kind: AdapterKind,
    pub availability: TransportAvailability,
    pub status_detail: String,
    pub adapters: Vec<DetectedAdapter>,
}

#[derive(Debug, Clone, Default)]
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

/// Scans `/dev` for Linux `i2c-dev` buses.
pub fn detect_i2c_buses() -> Vec<String> {
    let mut buses = Vec::new();
    #[cfg(target_os = "linux")]
    if let Ok(entries) = std::fs::read_dir("/dev") {
        for entry in entries.flatten() {
            let name = entry.file_name();
            let s = name.to_string_lossy();
            if s.starts_with("i2c-") {
                buses.push(format!("/dev/{s}"));
            }
        }
    }
    buses.sort();
    buses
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
pub fn scan_all_transports(prev_scan_count: u32) -> TransportScanReport {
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
        ];

        let status_message = if webserial_ok {
            "Checked 5 transports · WebSerial ready for USB Serial (I2C/I3C/CAN/SWD require desktop)".to_string()
        } else {
            "Checked 5 transports · Browser sandbox has no direct hardware bus access".to_string()
        };

        return TransportScanReport {
            entries,
            scan_count,
            status_message,
        };
    }

    #[cfg(not(target_arch = "wasm32"))]
    {
        let serial_adapters: Vec<DetectedAdapter> = detect_serial_ports()
            .into_iter()
            .map(|port| DetectedAdapter {
                kind: AdapterKind::Serial,
                label: format!("USB Serial ({port})"),
                path_or_id: port,
            })
            .collect();
        let i2c_adapters: Vec<DetectedAdapter> = detect_i2c_buses()
            .into_iter()
            .map(|bus| DetectedAdapter {
                kind: AdapterKind::I2c,
                label: format!("I2C Bus ({bus})"),
                path_or_id: bus,
            })
            .collect();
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

        let entries = vec![
            make_entry(AdapterKind::Serial, serial_adapters, "No /dev/ttyACM* or /dev/ttyUSB* ports found"),
            make_entry(AdapterKind::I2c, i2c_adapters, "No /dev/i2c-* buses detected"),
            make_entry(AdapterKind::I3c, i3c_adapters, "No /dev/i3c-* controllers detected"),
            make_entry(AdapterKind::Can, can_adapters, "No can* / vcan* SocketCAN interfaces up"),
            make_entry(AdapterKind::ProbeRs, probe_adapters, "No SWD debug probes reported by probe-rs"),
        ];

        let total_devices: usize = entries.iter().map(|e| e.adapters.len()).sum();
        let status_message = if total_devices > 0 {
            format!(
                "Checked 5 transports · {total_devices} connectable device{} found",
                if total_devices == 1 { "" } else { "s" }
            )
        } else {
            "Checked 5 transports · No physical adapters detected yet (plug in hardware and Refresh)".to_string()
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

#[cfg(target_os = "linux")]
impl Transport for LinuxSocketCanTransport {
    type Error = String;

    fn write(&mut self, node: u8, reg: u16, bytes: &[u8]) -> Result<(), TransportError<Self::Error>> {
        if bytes.len() > 5 {
            return Err(TransportError::BufferTooSmall);
        }
        let [reg_hi, reg_lo] = reg.to_be_bytes();
        let mut payload = [0u8; 8];
        payload[0] = barefoc_master::INST_WRITE;
        payload[1] = reg_hi;
        payload[2] = reg_lo;
        payload[3..3 + bytes.len()].copy_from_slice(bytes);
        self.write_frame(0x200 + node as u32, &payload[..3 + bytes.len()])
    }

    fn read(&mut self, node: u8, reg: u16, out: &mut [u8]) -> Result<(), TransportError<Self::Error>> {
        if out.len() > 8 {
            return Err(TransportError::BufferTooSmall);
        }
        let [reg_hi, reg_lo] = reg.to_be_bytes();
        let req = [barefoc_master::INST_READ, reg_hi, reg_lo, out.len() as u8];
        self.write_frame(0x200 + node as u32, &req)?;
        let resp = self.read_frame()?;
        let dlc = resp.can_dlc as usize;
        if dlc < out.len() {
            return Err(TransportError::Protocol("SocketCAN short response"));
        }
        out.copy_from_slice(&resp.data[..out.len()]);
        Ok(())
    }
}

/// Unified physical bus transport wrapper implementing `barefoc_master::Transport`.
pub enum HardwareTransport {
    #[cfg(target_os = "linux")]
    Serial(LinuxSerialTransport),
    #[cfg(target_os = "linux")]
    I2c(LinuxI2cTransport),
    #[cfg(target_os = "linux")]
    I3c(LinuxI3cTransport),
    #[cfg(target_os = "linux")]
    Can(LinuxSocketCanTransport),
    #[cfg(not(target_os = "linux"))]
    Unsupported,
}

impl Transport for HardwareTransport {
    type Error = String;

    fn write(&mut self, node: u8, reg: u16, bytes: &[u8]) -> Result<(), TransportError<Self::Error>> {
        match self {
            #[cfg(target_os = "linux")]
            Self::Serial(t) => t.write(node, reg, bytes),
            #[cfg(target_os = "linux")]
            Self::I2c(t) => t.write(node, reg, bytes),
            #[cfg(target_os = "linux")]
            Self::I3c(t) => t.write(node, reg, bytes),
            #[cfg(target_os = "linux")]
            Self::Can(t) => t.write(node, reg, bytes),
            #[cfg(not(target_os = "linux"))]
            Self::Unsupported => {
                let _ = (node, reg, bytes);
                Err(TransportError::Protocol("hardware transport unavailable on this target"))
            }
        }
    }

    fn read(&mut self, node: u8, reg: u16, out: &mut [u8]) -> Result<(), TransportError<Self::Error>> {
        match self {
            #[cfg(target_os = "linux")]
            Self::Serial(t) => t.read(node, reg, out),
            #[cfg(target_os = "linux")]
            Self::I2c(t) => t.read(node, reg, out),
            #[cfg(target_os = "linux")]
            Self::I3c(t) => t.read(node, reg, out),
            #[cfg(target_os = "linux")]
            Self::Can(t) => t.read(node, reg, out),
            #[cfg(not(target_os = "linux"))]
            Self::Unsupported => {
                let _ = (node, reg, out);
                Err(TransportError::Protocol("hardware transport unavailable on this target"))
            }
        }
    }

    fn send_packet(&mut self, packet: &[u8]) -> Result<(), TransportError<Self::Error>> {
        match self {
            #[cfg(target_os = "linux")]
            Self::Serial(t) => t.send_packet(packet),
            #[cfg(target_os = "linux")]
            Self::I2c(t) => t.send_packet(packet),
            #[cfg(target_os = "linux")]
            Self::I3c(t) => t.send_packet(packet),
            #[cfg(target_os = "linux")]
            Self::Can(t) => t.send_packet(packet),
            #[cfg(not(target_os = "linux"))]
            Self::Unsupported => {
                let _ = packet;
                Err(TransportError::Protocol("hardware transport unavailable on this target"))
            }
        }
    }
}
