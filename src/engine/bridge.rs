//! Transport abstraction bridging bareboot and barefoc-master.

use crate::engine::worker::SnifferProtocol;

/// Sniffer frame decoder utility to parse raw packets from bus protocols.
pub fn decode_raw_sniffer_packet(bytes: &[u8]) -> (SnifferProtocol, String) {
    if bytes.is_empty() {
        return (SnifferProtocol::Unknown, "Empty packet".to_string());
    }

    // Katapult bootloader check: starts with 0x01, 0x02, 0xF0, etc.
    if bytes[0] == 0xF0 || (bytes.len() >= 2 && bytes[0] == 0x01 && bytes[1] == 0x00) {
        return (SnifferProtocol::Katapult, format!("Katapult cmd=0x{:02X} len={}", bytes[0], bytes.len()));
    }

    // Dynamixel DXL2: header 0xFF, 0xFF, 0xFD, 0x00
    if bytes.len() >= 4 && bytes[0] == 0xFF && bytes[1] == 0xFF && bytes[2] == 0xFD && bytes[3] == 0x00 {
        let id = if bytes.len() > 4 { bytes[4] } else { 0 };
        let inst = if bytes.len() > 7 { bytes[7] } else { 0 };
        let inst_name = match inst {
            0x01 => "PING",
            0x02 => "READ",
            0x03 => "WRITE",
            0x82 => "SYNC_WRITE",
            _ => "CUSTOM",
        };
        return (SnifferProtocol::Dxl2, format!("DXL2 ID={id} {inst_name} len={}", bytes.len()));
    }

    // MultiBus: header 0xAA, 0x55
    if bytes.len() >= 2 && bytes[0] == 0xAA && bytes[1] == 0x55 {
        let opcode = if bytes.len() > 4 { bytes[4] } else { 0 };
        return (SnifferProtocol::MultiBus, format!("MultiBus op=0x{opcode:02X} len={}", bytes.len()));
    }

    // ASCII Commander
    if let Ok(s) = std::str::from_utf8(bytes) {
        let trimmed = s.trim();
        if trimmed.starts_with('M') || trimmed.starts_with('V') || trimmed.starts_with('T') || trimmed.starts_with('C') {
            return (SnifferProtocol::Commander, format!("Commander: {trimmed}"));
        }
    }

    (SnifferProtocol::Unknown, format!("Raw bytes len={}", bytes.len()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_decode_dxl2() {
        let dxl = [0xFF, 0xFF, 0xFD, 0x00, 0x01, 0x03, 0x00, 0x01, 0x19, 0x4E];
        let (proto, desc) = decode_raw_sniffer_packet(&dxl);
        assert_eq!(proto, SnifferProtocol::Dxl2);
        assert!(desc.contains("PING"));
    }

    #[test]
    fn test_decode_commander() {
        let cmd = b"V15.5\n";
        let (proto, desc) = decode_raw_sniffer_packet(cmd);
        assert_eq!(proto, SnifferProtocol::Commander);
        assert!(desc.contains("V15.5"));
    }
}
