import fs from 'node:fs';
import path from 'node:path';

const targetDir = path.resolve(process.argv[2] || '../../bare-commons');
const multibusSrc = path.resolve(process.argv[3] || '../../bareBoot/crates/bareboot-protocol/src/multibus.rs');

if (fs.existsSync(path.join(targetDir, 'Cargo.toml'))) {
  process.exit(0);
}

fs.mkdirSync(path.join(targetDir, 'src'), { recursive: true });

fs.writeFileSync(
  path.join(targetDir, 'Cargo.toml'),
  `[package]
name = "bare-commons"
version = "0.1.0"
edition = "2021"
license = "MIT"
description = "Shared no_std CRC, boot mailbox, and multibus wire primitives"

[dependencies]
`
);

fs.writeFileSync(
  path.join(targetDir, 'src/lib.rs'),
  `#![no_std]
pub const MAX_FRAME_BYTES: usize = 192;
pub mod boot;
pub mod crc;
pub mod multibus_wire;
`
);

fs.writeFileSync(
  path.join(targetDir, 'src/crc.rs'),
  `pub fn crc16_ccitt(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xffff;
    for &byte in data {
        let mut data = byte ^ (crc & 0xff) as u8;
        data ^= data << 4;
        crc = (((data as u16) << 8) | (crc >> 8))
            ^ ((data as u16) >> 4)
            ^ ((data as u16) << 3);
    }
    crc
}

pub fn crc32_update(mut crc: u32, data: &[u8]) -> u32 {
    for &byte in data {
        crc ^= byte as u32;
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
        }
    }
    crc
}

pub fn crc32(data: &[u8]) -> u32 {
    !crc32_update(0xFFFF_FFFF, data)
}

pub fn crc32_ieee(data: &[u8]) -> u32 {
    crc32(data)
}
`
);

fs.writeFileSync(
  path.join(targetDir, 'src/boot.rs'),
  `use crate::crc::crc32;

pub const BAREBOOT_MAGIC: u64 = 0x2174_6f6f_426e_6143;
pub const REQUEST_BOOTLOADER: u64 = 0x5984_E3FA_6CA1_589B;
pub const REQUEST_CANBOOT: u64 = 0x5984_E3FA_6CA1_589B;
pub const REQUEST_APP: u64 = 0x4649_5348_4150_5031;
pub const REQUEST_START_APP: u64 = 0x7b06_ec45_a9a8_243d;
pub const SOFT_RESET_MAILBOX_ADDR: usize = 0x2000_7FE0;
pub const SERIAL_BL_REQ: &[u8] = b"~ \\x1c Request Serial Bootloader!! ~";
pub const I2C_CMD_ENTER_BOOTLOADER: u8 = 0xF0;
pub const CAN_ADMIN_REBOOT_ID: u32 = 0x3F0;
pub const CAN_CMD_REBOOT: u8 = 0x02;

pub mod ccc {
    pub const I3C_BROADCAST_ADDR: u8 = 0x7E;
    pub const DIRECT_ENEC: u8 = 0x00;
    pub const DIRECT_DISEC: u8 = 0x01;
    pub const DIRECT_RSTDAA: u8 = 0x06;
    pub const BCAST_ENTDAA: u8 = 0x07;
    pub const BCAST_RSTACT: u8 = 0x2A;
    pub const DIRECT_SETDASA: u8 = 0x87;
    pub const DIRECT_RSTACT: u8 = 0x9A;
    pub const DIRECT_RSTACT_ALT: u8 = 0xAA;
    pub const RSTACT_DEF_NO_RESET: u8 = 0x00;
    pub const RSTACT_DEF_PERIPH_RESET: u8 = 0x01;
    pub const RSTACT_DEF_TGT_RESET: u8 = 0x02;
}

#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SoftResetMailbox {
    pub magic: u64,
    pub dynamic_node_id: u8,
    pub bus_type: u8,
    pub flags: u16,
    pub can_assigned_id: u32,
    pub reserved: [u32; 3],
    pub crc32: u32,
}

impl SoftResetMailbox {
    pub const SIZE: usize = 32;
    pub const PAYLOAD_LEN: usize = 28;
    pub const ADDRESS: usize = SOFT_RESET_MAILBOX_ADDR;
    pub const BUS_TYPE_I2C: u8 = 0;
    pub const BUS_TYPE_I3C: u8 = 1;
    pub const BUS_TYPE_CAN: u8 = 2;
    pub const BUS_TYPE_UART: u8 = 3;
    pub const BUS_TYPE_USB: u8 = 4;

    pub fn new(magic: u64, dynamic_node_id: u8, bus_type: u8) -> Self {
        let mut mb = Self {
            magic,
            dynamic_node_id,
            bus_type,
            flags: 0,
            can_assigned_id: 0,
            reserved: [0; 3],
            crc32: 0,
        };
        mb.crc32 = mb.compute_crc32();
        mb
    }

    pub fn compute_crc32(&self) -> u32 {
        let bytes = self.to_bytes();
        crc32(&bytes[..Self::PAYLOAD_LEN])
    }

    pub fn is_valid(&self) -> bool {
        (self.magic == REQUEST_CANBOOT || self.magic == REQUEST_APP)
            && self.crc32 == self.compute_crc32()
    }

    pub fn to_bytes(&self) -> [u8; 32] {
        let mut bytes = [0u8; 32];
        bytes[0..8].copy_from_slice(&self.magic.to_le_bytes());
        bytes[8] = self.dynamic_node_id;
        bytes[9] = self.bus_type;
        bytes[10..12].copy_from_slice(&self.flags.to_le_bytes());
        bytes[12..16].copy_from_slice(&self.can_assigned_id.to_le_bytes());
        bytes[16..20].copy_from_slice(&self.reserved[0].to_le_bytes());
        bytes[20..24].copy_from_slice(&self.reserved[1].to_le_bytes());
        bytes[24..28].copy_from_slice(&self.reserved[2].to_le_bytes());
        bytes[28..32].copy_from_slice(&self.crc32.to_le_bytes());
        bytes
    }

    pub fn from_bytes(bytes: &[u8; 32]) -> Self {
        let magic = u64::from_le_bytes([
            bytes[0], bytes[1], bytes[2], bytes[3], bytes[4], bytes[5], bytes[6], bytes[7],
        ]);
        let dynamic_node_id = bytes[8];
        let bus_type = bytes[9];
        let flags = u16::from_le_bytes([bytes[10], bytes[11]]);
        let can_assigned_id = u32::from_le_bytes([bytes[12], bytes[13], bytes[14], bytes[15]]);
        let reserved = [
            u32::from_le_bytes([bytes[16], bytes[17], bytes[18], bytes[19]]),
            u32::from_le_bytes([bytes[20], bytes[21], bytes[22], bytes[23]]),
            u32::from_le_bytes([bytes[24], bytes[25], bytes[26], bytes[27]]),
        ];
        let crc32 = u32::from_le_bytes([bytes[28], bytes[29], bytes[30], bytes[31]]);
        Self {
            magic,
            dynamic_node_id,
            bus_type,
            flags,
            can_assigned_id,
            reserved,
            crc32,
        }
    }
}
`
);

let mb = fs.readFileSync(multibusSrc, 'utf8');
// Strip trailing unit test module if any and replace crate:: imports with local primitives
const testIdx = mb.indexOf('#[cfg(test)]');
if (testIdx !== -1) {
  mb = mb.slice(0, testIdx);
}
mb = mb.replace(
  'use crate::{crc16_ccitt, ProtocolError, KATAPULT_UUID_SEED};',
  `use crate::crc::crc16_ccitt;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WireError {
    BufferTooSmall,
    InvalidFrame,
}

type ProtocolError = WireError;`
);
// Remove node_uid_from_uid (re-provided by bareboot-protocol::multibus)
mb = mb.replace(
  /pub fn node_uid_from_uid\(uid: &\[u8\]\) -> u64 \{[\s\S]*?\n\}/,
  ''
);

fs.writeFileSync(path.join(targetDir, 'src/multibus_wire.rs'), mb);
console.log(`[bareConfig] Synthesized fallback bare-commons at ${targetDir}`);
