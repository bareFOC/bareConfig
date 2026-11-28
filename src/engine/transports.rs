//! Host-side `barefoc_master::Transport` adapters and OS adapter/probe auto-detection.
//!
//! Supports Linux Serial (`/dev/ttyACM*`, `/dev/ttyUSB*`), Linux I2C (`/dev/i2c-*`),
//! Linux I3C (`/dev/i3c-*`), Linux SocketCAN (`can*`), and `probe-rs` SWD probe
//! discovery.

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

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DetectedAdapter {
    pub kind: AdapterKind,
    pub label: String,
    pub path_or_id: String,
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
