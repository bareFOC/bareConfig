//! Declarative BSP schema definitions for BareFOC (`barefoc.cfg`) and BareBoot (`bareboot.cfg`).

use serde::{Deserialize, Deserializer, Serialize, Serializer};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

/// Pull-resistor configuration parsed from Klipper-style pin prefixes (`^` = Up, `~` = Down).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PinPull {
    #[default]
    None,
    Up,
    Down,
}

/// Klipper-style pin specification supporting `!` (active-low / inverted), `^` (pull-up),
/// and `~` (pull-down) prefixes in any order before the pin name (e.g. `"^!PB12"`).
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct PinSpec {
    pub pin: String,
    pub inverted: bool,
    pub pull: PinPull,
}

impl PinSpec {
    /// Parses a Klipper-style pin specification string (e.g. `"^!PB12"`, `"!PA9"`, `"PB5"`).
    pub fn parse(raw: &str) -> Self {
        let mut rest = raw.trim();
        let mut inverted = false;
        let mut pull = PinPull::None;
        while let Some(b) = rest.as_bytes().first().copied() {
            match b {
                b'!' => inverted = true,
                b'^' => pull = PinPull::Up,
                b'~' => pull = PinPull::Down,
                _ => break,
            }
            rest = &rest[1..];
        }
        Self {
            pin: rest.trim().to_string(),
            inverted,
            pull,
        }
    }

    /// Returns the bare pin identifier without modifier prefixes (e.g. `"PB12"`).
    pub fn as_pin_name(&self) -> &str {
        &self.pin
    }

    /// Formats the pin specification in canonical Klipper syntax (`^` / `~`, then `!`, then pin).
    pub fn to_klipper_string(&self) -> String {
        let mut s = String::new();
        match self.pull {
            PinPull::Up => s.push('^'),
            PinPull::Down => s.push('~'),
            PinPull::None => {}
        }
        if self.inverted {
            s.push('!');
        }
        s.push_str(&self.pin);
        s
    }
}

impl fmt::Display for PinSpec {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.to_klipper_string())
    }
}

impl From<&str> for PinSpec {
    fn from(s: &str) -> Self {
        Self::parse(s)
    }
}

impl Serialize for PinSpec {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        serializer.serialize_str(&self.to_klipper_string())
    }
}

impl<'de> Deserialize<'de> for PinSpec {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let s = String::deserialize(deserializer)?;
        Ok(Self::parse(&s))
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BarefocBoardConfig {
    pub board: BoardInfo,
    #[serde(default)]
    pub memory: MemoryLayout,
    #[serde(default)]
    pub communication: BTreeMap<String, CommunicationPortConfig>,
    #[serde(default)]
    pub bootloader: BootloaderConfig,
    #[serde(default)]
    pub safety: SafetyLimits,
    #[serde(default)]
    pub defaults: RuntimeDefaults,
    #[serde(default)]
    pub kinematics: KinematicsConfig,
    #[serde(
        deserialize_with = "deserialize_gate_driver_map",
        serialize_with = "serialize_gate_driver_map"
    )]
    pub gate_driver: BTreeMap<String, GateDriverConfig>,
    #[serde(default)]
    pub sensor: BTreeMap<String, SensorInstanceConfig>,
    #[serde(default)]
    pub assets: BundledAssets,
}

impl BarefocBoardConfig {
    /// Returns the primary gate driver (`"default"` if present, else the first entry).
    pub fn primary_gate_driver(&self) -> Option<(&str, &GateDriverConfig)> {
        self.gate_driver
            .get("default")
            .map(|gd| ("default", gd))
            .or_else(|| self.gate_driver.iter().next().map(|(k, v)| (k.as_str(), v)))
    }
    /// Returns the primary host-facing communication port (`target` or `both` role),
    /// preferring `"host"` if present.
    pub fn primary_host_port(&self) -> Option<(&str, &CommunicationPortConfig)> {
        if let Some(p) = self.communication.get("host") {
            let role = p.role.to_ascii_lowercase();
            if role == "target" || role == "both" {
                return Some(("host", p));
            }
        }
        self.communication
            .iter()
            .find(|(_, p)| {
                let role = p.role.to_ascii_lowercase();
                role == "target" || role == "both"
            })
            .map(|(k, v)| (k.as_str(), v))
            .or_else(|| self.communication.iter().next().map(|(k, v)| (k.as_str(), v)))
    }

    /// Returns all communication ports with `bootloader = true`.
    pub fn bootloader_ports(&self) -> Vec<(&str, &CommunicationPortConfig)> {
        self.communication
            .iter()
            .filter(|(_, p)| p.bootloader)
            .map(|(k, v)| (k.as_str(), v))
            .collect()
    }

    /// Returns the primary sensor instance, preferring `"motor"` or `"ext0"` if present.
    pub fn primary_sensor(&self) -> Option<(&str, &SensorInstanceConfig)> {
        self.sensor
            .get("motor")
            .map(|s| ("motor", s))
            .or_else(|| self.sensor.get("ext0").map(|s| ("ext0", s)))
            .or_else(|| self.sensor.iter().next().map(|(k, v)| (k.as_str(), v)))
    }

    /// Returns the combined `SUPPORTED_SENSORS_MASK` bitmask across all sensor instances.
    pub fn supported_sensors_mask(&self) -> u16 {
        let mut mask = 0u16;
        for s in self.sensor.values() {
            mask |= s.supported_mask();
        }
        mask
    }

    /// Resolves safe boot pin states by auto-deriving from `[gate_driver]` (and
    /// `can_enable_pin` if present) and merging/overriding with explicit `[board] initial_pins`.
    pub fn resolved_initial_pins(&self) -> Vec<ResolvedSafePin> {
        let mut resolved: Vec<ResolvedSafePin> = Vec::new();
        let mut push_derived = |pin: &PinSpec, inverted: bool, pull: PinPull, source: &'static str| {
            let name = pin.as_pin_name().trim();
            if name.is_empty() {
                return;
            }
            let key = name.to_ascii_uppercase();
            if resolved.iter().any(|r| r.spec.as_pin_name().to_ascii_uppercase() == key) {
                return;
            }
            resolved.push(ResolvedSafePin {
                spec: PinSpec {
                    pin: name.to_string(),
                    inverted,
                    pull,
                },
                source: SafePinSource::Derived(source),
            });
        };

        for gd in self.gate_driver.values() {
            if let Some(sleep) = &gd.sleep_pin {
                push_derived(sleep, true, PinPull::None, "gate_driver.sleep_pin");
            }
            for en in &gd.en_pin {
                push_derived(en, true, PinPull::None, "gate_driver.en_pin");
            }
            for pwm in &gd.pwm_pin {
                push_derived(pwm, true, PinPull::None, "gate_driver.pwm_pin");
            }
            for hp in &gd.high_pwm_pin {
                push_derived(hp, true, PinPull::None, "gate_driver.high_pwm_pin");
            }
            for lp in &gd.low_pwm_pin {
                push_derived(lp, true, PinPull::None, "gate_driver.low_pwm_pin");
            }
            if let Some(cs) = &gd.cs_pin {
                // Active-low CS (`!PC4`) idles high (`PC4`); active-high CS idles low (`!pin`).
                push_derived(cs, !cs.inverted, PinPull::None, "gate_driver.cs_pin");
            }
        }

        for port in self.communication.values() {
            if let Some(can_en) = &port.can_enable_pin {
                // Active-high CAN enable idles low (`!pin`); active-low standby idles high (`pin`).
                push_derived(can_en, !can_en.inverted, PinPull::None, "communication.can_enable_pin");
            }
        }

        for explicit in &self.board.initial_pins {
            let key = explicit.as_pin_name().to_ascii_uppercase();
            if key.is_empty() {
                continue;
            }
            if let Some(existing) = resolved
                .iter_mut()
                .find(|r| r.spec.as_pin_name().to_ascii_uppercase() == key)
            {
                existing.spec = explicit.clone();
                existing.source = SafePinSource::Explicit;
            } else {
                resolved.push(ResolvedSafePin {
                    spec: explicit.clone(),
                    source: SafePinSource::Explicit,
                });
            }
        }

        resolved
    }
}

/// Origin of a resolved safe startup pin.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SafePinSource {
    Derived(&'static str),
    Explicit,
}

impl SafePinSource {
    pub fn label(&self) -> &'static str {
        match self {
            Self::Derived(src) => src,
            Self::Explicit => "board.initial_pins",
        }
    }
}

/// A resolved safe startup pin with its boot polarity/pull and origin.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ResolvedSafePin {
    pub spec: PinSpec,
    pub source: SafePinSource,
}

/// Raw deserialization helper allowing `[memory]` and its fields to be omitted
/// and auto-derived from `board.mcu` + `bootloader`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq, Default)]
pub struct RawMemoryLayout {
    pub flash_origin: Option<u32>,
    pub flash_size: Option<u32>,
    pub ram_origin: Option<u32>,
    pub ram_size: Option<u32>,
    pub bootloader_origin: Option<u32>,
    pub bootloader_size: Option<u32>,
    pub app_origin: Option<u32>,
    pub app_size: Option<u32>,
    pub nvm_origin: Option<u32>,
    pub nvm_size: Option<u32>,
    pub page_size: Option<u32>,
}

#[derive(Debug, Clone, Deserialize)]
struct RawBarefocBoardConfig {
    pub board: BoardInfo,
    #[serde(default)]
    pub memory: RawMemoryLayout,
    #[serde(default)]
    pub communication: BTreeMap<String, CommunicationPortConfig>,
    #[serde(default)]
    pub bootloader: BootloaderConfig,
    #[serde(default)]
    pub safety: SafetyLimits,
    #[serde(default)]
    pub defaults: RuntimeDefaults,
    #[serde(default)]
    pub kinematics: KinematicsConfig,
    #[serde(deserialize_with = "deserialize_gate_driver_map")]
    pub gate_driver: BTreeMap<String, GateDriverConfig>,
    #[serde(default)]
    pub sensor: BTreeMap<String, SensorInstanceConfig>,
    #[serde(default)]
    pub assets: BundledAssets,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BoardInfo {
    #[serde(default)]
    pub name: String,
    #[serde(default)]
    pub description: String,
    pub mcu: String,
    #[serde(default)]
    pub family: String,
    #[serde(default)]
    pub system_clock_hz: u32,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub status_leds: Vec<PinSpec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub initial_pins: Vec<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vbus_adc_peripheral: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vbus_adc_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vbus_divider_scale: Option<f32>,
}

impl BoardInfo {
    /// Infers `family` and `system_clock_hz` from `mcu` when omitted in TOML.
    pub fn apply_mcu_defaults(&mut self) {
        let mcu_lower = self.mcu.to_ascii_lowercase();
        if self.family.trim().is_empty() {
            self.family = if mcu_lower.starts_with("stm32h5") {
                "stm32h5".to_string()
            } else if mcu_lower.starts_with("stm32g4") {
                "stm32g4".to_string()
            } else if mcu_lower.starts_with("stm32f4") {
                "stm32f4".to_string()
            } else if mcu_lower.starts_with("stm32f1") {
                "stm32f1".to_string()
            } else {
                "stm32".to_string()
            };
        }
        if self.system_clock_hz == 0 {
            self.system_clock_hz = if mcu_lower.starts_with("stm32h503") {
                250_000_000
            } else if mcu_lower.starts_with("stm32g431") || mcu_lower.starts_with("stm32g474") {
                170_000_000
            } else if mcu_lower.starts_with("stm32f405") || mcu_lower.starts_with("stm32f407") {
                168_000_000
            } else if mcu_lower.starts_with("stm32f446") {
                180_000_000
            } else {
                64_000_000
            };
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq, Default)]
pub struct MemoryLayout {
    pub flash_origin: u32,
    pub flash_size: u32,
    pub ram_origin: u32,
    pub ram_size: u32,
    pub bootloader_origin: Option<u32>,
    pub bootloader_size: Option<u32>,
    pub app_origin: u32,
    pub app_size: u32,
    pub nvm_origin: Option<u32>,
    pub nvm_size: Option<u32>,
    pub page_size: Option<u32>,
}

impl MemoryLayout {
    /// Derive default flash/RAM/bootloader/app/NVM layout from `board.mcu` and `bootloader`,
    /// applying any explicit `[memory]` overrides on top.
    pub fn derive(
        board: &BoardInfo,
        bootloader: &BootloaderConfig,
        overrides: &RawMemoryLayout,
    ) -> Self {
        let mcu_lower = board.mcu.to_ascii_lowercase();
        let (base_flash_origin, base_flash_size, base_ram_origin, base_ram_size, base_page_size) =
            if mcu_lower.starts_with("stm32h503") {
                (0x0800_0000u32, 131_072u32, 0x2000_0000u32, 32_768u32, 8_192u32)
            } else if mcu_lower.starts_with("stm32g431") {
                (0x0800_0000u32, 131_072u32, 0x2000_0000u32, 32_768u32, 2_048u32)
            } else if mcu_lower.starts_with("stm32g474") {
                (0x0800_0000u32, 524_288u32, 0x2000_0000u32, 131_072u32, 2_048u32)
            } else if mcu_lower.starts_with("stm32f405") || mcu_lower.starts_with("stm32f407") {
                (0x0800_0000u32, 1_048_576u32, 0x2000_0000u32, 131_072u32, 16_384u32)
            } else if mcu_lower.starts_with("stm32f446") {
                (0x0800_0000u32, 524_288u32, 0x2000_0000u32, 131_072u32, 16_384u32)
            } else {
                (0x0800_0000u32, 131_072u32, 0x2000_0000u32, 32_768u32, 2_048u32)
            };

        let flash_origin = overrides.flash_origin.unwrap_or(base_flash_origin);
        let flash_size = overrides.flash_size.unwrap_or(base_flash_size);
        let ram_origin = overrides.ram_origin.unwrap_or(base_ram_origin);
        let ram_size = overrides.ram_size.unwrap_or(base_ram_size);
        let page_size = overrides.page_size.or(Some(base_page_size));

        let is_katapult = bootloader.bootloader_type.eq_ignore_ascii_case("katapult");
        let default_nvm_size = if is_katapult { 8_192u32 } else { 16_384u32 };
        let default_commit_reserve = if is_katapult { 0u32 } else { 8_192u32 };

        let nvm_size = overrides.nvm_size.or(Some(default_nvm_size));
        let nvm_origin = overrides
            .nvm_origin
            .or_else(|| Some(flash_origin + flash_size - nvm_size.unwrap_or(0)));

        let (bootloader_origin, bootloader_size, app_origin, app_size) = if bootloader.enabled {
            let bl_origin = overrides.bootloader_origin.unwrap_or(flash_origin);
            let bl_size = overrides
                .bootloader_size
                .unwrap_or(if is_katapult { 8_192 } else { 16_384 });
            let app_orig = overrides.app_origin.unwrap_or(bl_origin + bl_size);
            let app_sz = overrides.app_size.unwrap_or_else(|| {
                flash_size
                    .saturating_sub(bl_size)
                    .saturating_sub(default_commit_reserve)
                    .saturating_sub(nvm_size.unwrap_or(0))
            });
            (Some(bl_origin), Some(bl_size), app_orig, app_sz)
        } else {
            let app_orig = overrides.app_origin.unwrap_or(flash_origin);
            let app_sz = overrides.app_size.unwrap_or_else(|| {
                flash_size
                    .saturating_sub(default_commit_reserve)
                    .saturating_sub(nvm_size.unwrap_or(0))
            });
            (overrides.bootloader_origin, overrides.bootloader_size, app_orig, app_sz)
        };

        Self {
            flash_origin,
            flash_size,
            ram_origin,
            ram_size,
            bootloader_origin,
            bootloader_size,
            app_origin,
            app_size,
            nvm_origin,
            nvm_size,
            page_size,
        }
    }
}

fn default_role_target() -> String {
    "target".to_string()
}

/// Semantic `[communication.<name>]` port configuration.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq, Default)]
pub struct CommunicationPortConfig {
    #[serde(default)]
    pub protocol: String,
    #[serde(default = "default_role_target")]
    pub role: String,
    #[serde(default)]
    pub bootloader: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bitrate: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub peripheral: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mux: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mux_address: Option<u8>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scl_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sda_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tx_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rx_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sck_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub miso_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mosi_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub can_enable_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub address: Option<u8>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub alt_i2c_peripheral: Option<String>,
}

impl CommunicationPortConfig {
    /// Infers `protocol` and numbered `peripheral` from the `[communication.<name>]` section key.
    pub fn infer_from_key(&mut self, port_name: &str) {
        let lower = port_name.to_ascii_lowercase();
        if self.protocol.trim().is_empty() {
            self.protocol = if lower.starts_with("i3c") {
                "i3c".to_string()
            } else if lower.starts_with("i2c") {
                "i2c".to_string()
            } else if lower.starts_with("uart") || lower.starts_with("usart") {
                "uart".to_string()
            } else if lower.starts_with("spi") {
                "spi".to_string()
            } else if lower.starts_with("fdcan") || lower.starts_with("can") {
                "can".to_string()
            } else if lower.starts_with("usb") {
                "usb".to_string()
            } else if lower.starts_with("rtt") {
                "rtt".to_string()
            } else {
                String::new()
            };
        }

        if self.peripheral.is_none() {
            if let Some(last_non_digit) = lower.rfind(|c: char| !c.is_ascii_digit()) {
                let (prefix, suffix) = lower.split_at(last_non_digit + 1);
                if !suffix.is_empty() && suffix.chars().all(|c| c.is_ascii_digit()) {
                    let peri = match prefix {
                        "i3c" => Some(format!("I3C{suffix}")),
                        "i2c" => Some(format!("I2C{suffix}")),
                        "spi" => Some(format!("SPI{suffix}")),
                        "uart" | "usart" => Some(format!("USART{suffix}")),
                        "can" | "fdcan" => Some(format!("FDCAN{suffix}")),
                        _ => None,
                    };
                    self.peripheral = peri;
                }
            }
        }
    }

    /// Returns the primary TX / SCL pin (`scl_pin` or `tx_pin`).
    pub fn primary_tx_scl_pin(&self) -> Option<&PinSpec> {
        self.scl_pin.as_ref().or(self.tx_pin.as_ref())
    }

    /// Returns the primary RX / SDA pin (`sda_pin` or `rx_pin`).
    pub fn primary_rx_sda_pin(&self) -> Option<&PinSpec> {
        self.sda_pin.as_ref().or(self.rx_pin.as_ref())
    }

    /// Returns all configured pins on this communication port.
    pub fn pins(&self) -> Vec<(&'static str, &PinSpec)> {
        let mut out = Vec::new();
        if let Some(p) = &self.scl_pin {
            out.push(("scl_pin", p));
        }
        if let Some(p) = &self.sda_pin {
            out.push(("sda_pin", p));
        }
        if let Some(p) = &self.tx_pin {
            out.push(("tx_pin", p));
        }
        if let Some(p) = &self.rx_pin {
            out.push(("rx_pin", p));
        }
        if let Some(p) = &self.sck_pin {
            out.push(("sck_pin", p));
        }
        if let Some(p) = &self.miso_pin {
            out.push(("miso_pin", p));
        }
        if let Some(p) = &self.mosi_pin {
            out.push(("mosi_pin", p));
        }
        if let Some(p) = &self.can_enable_pin {
            out.push(("can_enable_pin", p));
        }
        out
    }

    /// Validates a single `[communication.<name>]` port definition.
    pub fn validate(&self, port_name: &str) -> Result<(), String> {
        let proto = self.protocol.to_ascii_lowercase();
        match proto.as_str() {
            "i3c" | "i2c" | "spi" | "can" | "fdcan" | "uart" | "usb" | "rtt" => {}
            other => {
                return Err(format!(
                    "[communication.{port_name}]: unsupported protocol '{other}'"
                ));
            }
        }

        let role = self.role.to_ascii_lowercase();
        match role.as_str() {
            "target" | "master" | "both" => {}
            other => {
                return Err(format!(
                    "[communication.{port_name}]: invalid role '{other}' (expected target, master, or both)"
                ));
            }
        }

        if self.bootloader && role == "master" {
            return Err(format!(
                "[communication.{port_name}]: bootloader = true is only valid when role is 'target' or 'both'"
            ));
        }

        if matches!(proto.as_str(), "uart" | "can" | "fdcan") && self.bitrate.is_none() {
            return Err(format!(
                "[communication.{port_name}]: bitrate is required for async protocol '{proto}'"
            ));
        }

        if (self.mux.is_some() || self.mux_address.is_some()) && (proto != "i2c" || role == "target")
        {
            return Err(format!(
                "[communication.{port_name}]: mux / mux_address is only valid on i2c master/both buses"
            ));
        }

        Ok(())
    }
}

/// Validates all `[communication.<name>]` ports and checks for GPIO pin conflicts.
pub fn validate_communication_ports(
    ports: &BTreeMap<String, CommunicationPortConfig>,
) -> Result<(), String> {
    let mut claimed_pins: BTreeMap<String, String> = BTreeMap::new();
    for (port_name, port) in ports {
        port.validate(port_name)?;
        for (field_name, pin_spec) in port.pins() {
            let pin = pin_spec.as_pin_name().to_ascii_uppercase();
            if pin.is_empty() {
                continue;
            }
            if let Some(prev_port) = claimed_pins.insert(pin.clone(), port_name.clone()) {
                return Err(format!(
                    "Pin conflict: GPIO pin {pin} ({field_name}) in [communication.{port_name}] is already claimed by [communication.{prev_port}]"
                ));
            }
        }
    }
    Ok(())
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct BootloaderConfig {
    #[serde(default = "default_true")]
    pub enabled: bool,
    #[serde(rename = "type", default = "default_bootloader_type")]
    pub bootloader_type: String,
    #[serde(default = "default_boot_window")]
    pub boot_window_ms: u32,
    #[serde(default = "default_true")]
    pub preserve_nvm: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub status_led: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mailbox_address: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mailbox_magic: Option<u64>,
}

impl Default for BootloaderConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            bootloader_type: default_bootloader_type(),
            boot_window_ms: default_boot_window(),
            preserve_nvm: true,
            status_led: None,
            mailbox_address: Some(0x2000_7FF8),
            mailbox_magic: Some(0x5984_E3FA_6CA1_589B),
        }
    }
}

fn default_true() -> bool {
    true
}

fn default_bootloader_type() -> String {
    "bareboot".to_string()
}

fn default_boot_window() -> u32 {
    250
}

fn default_max_voltage_v() -> f32 { 24.0 }
fn default_max_current_a() -> f32 { 10.0 }
fn default_max_velocity_rad_s() -> f32 { 200.0 }

/// Hard PCB safety ceilings and fault trip thresholds (`[safety]`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SafetyLimits {
    #[serde(default = "default_max_voltage_v")]
    pub max_voltage_v: f32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_bus_voltage_v: Option<f32>,
    #[serde(default = "default_max_current_a")]
    pub max_current_a: f32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub continuous_current_a: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub i2t_limit: Option<f32>,
    #[serde(default = "default_max_velocity_rad_s")]
    pub max_velocity_rad_s: f32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub temp_limit_mosfet_c: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub temp_limit_mcu_c: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub temp_limit_motor_c: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stall_timeout_ms: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub comm_timeout_ms: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub runaway_timeout_ms: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_angle_jump_rad: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_enable_step_rad: Option<f32>,
}

impl Default for SafetyLimits {
    fn default() -> Self {
        Self {
            max_voltage_v: default_max_voltage_v(),
            min_bus_voltage_v: None,
            max_current_a: default_max_current_a(),
            continuous_current_a: None,
            i2t_limit: None,
            max_velocity_rad_s: default_max_velocity_rad_s(),
            temp_limit_mosfet_c: None,
            temp_limit_mcu_c: None,
            temp_limit_motor_c: None,
            stall_timeout_ms: None,
            comm_timeout_ms: None,
            runaway_timeout_ms: None,
            max_angle_jump_rad: None,
            max_enable_step_rad: None,
        }
    }
}

/// Initial runtime operating defaults (`[defaults]`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct RuntimeDefaults {
    #[serde(default = "default_node_id")]
    pub node_id: u8,
    #[serde(default = "default_pole_pairs")]
    pub pole_pairs: u8,
    #[serde(default = "default_voltage_limit")]
    pub voltage_limit: f32,
    #[serde(default = "default_current_limit")]
    pub current_limit: f32,
    #[serde(default = "default_velocity_limit")]
    pub velocity_limit: f32,
    #[serde(default = "default_pid_vel_p")]
    pub pid_velocity_p: f32,
    #[serde(default = "default_pid_vel_i")]
    pub pid_velocity_i: f32,
    #[serde(default = "default_pid_vel_d")]
    pub pid_velocity_d: f32,
    #[serde(default = "default_pid_vel_ramp")]
    pub pid_velocity_output_ramp: f32,
    #[serde(default = "default_pid_ang_p")]
    pub pid_angle_p: f32,
    #[serde(default = "default_pid_ang_i")]
    pub pid_angle_i: f32,
    #[serde(default = "default_pid_ang_d")]
    pub pid_angle_d: f32,
    #[serde(default = "default_lpf_vel_tf")]
    pub lpf_velocity_tf: f32,
    #[serde(default = "default_lpf_ang_tf")]
    pub lpf_angle_tf: f32,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct KinematicsConfig {
    #[serde(default = "default_topology")]
    pub topology: String,
    #[serde(default = "default_sensor_map")]
    pub sensor_map: [u8; 4],
    #[serde(default = "default_gear_ratio")]
    pub gear_ratio: f32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub soft_limit_min_rad: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub soft_limit_max_rad: Option<f32>,
}

impl Default for KinematicsConfig {
    fn default() -> Self {
        Self {
            topology: default_topology(),
            sensor_map: default_sensor_map(),
            gear_ratio: default_gear_ratio(),
            soft_limit_min_rad: None,
            soft_limit_max_rad: None,
        }
    }
}

fn default_node_id() -> u8 { 1 }
fn default_pole_pairs() -> u8 { 7 }
fn default_voltage_limit() -> f32 { 6.0 }
fn default_current_limit() -> f32 { 2.0 }
fn default_velocity_limit() -> f32 { 50.0 }
fn default_pid_vel_p() -> f32 { 0.25 }
fn default_pid_vel_i() -> f32 { 3.5 }
fn default_pid_vel_d() -> f32 { 0.001 }
fn default_pid_vel_ramp() -> f32 { 100.0 }
fn default_pid_ang_p() -> f32 { 25.0 }
fn default_pid_ang_i() -> f32 { 0.0 }
fn default_pid_ang_d() -> f32 { 0.05 }
fn default_lpf_vel_tf() -> f32 { 0.015 }
fn default_lpf_ang_tf() -> f32 { 0.0 }
fn default_gear_ratio() -> f32 { 1.0 }
fn default_topology() -> String { "four_1dof".to_string() }
fn default_sensor_map() -> [u8; 4] { [0, 1, 2, 3] }

impl Default for RuntimeDefaults {
    fn default() -> Self {
        Self {
            node_id: default_node_id(),
            pole_pairs: default_pole_pairs(),
            voltage_limit: default_voltage_limit(),
            current_limit: default_current_limit(),
            velocity_limit: default_velocity_limit(),
            pid_velocity_p: default_pid_vel_p(),
            pid_velocity_i: default_pid_vel_i(),
            pid_velocity_d: default_pid_vel_d(),
            pid_velocity_output_ramp: default_pid_vel_ramp(),
            pid_angle_p: default_pid_ang_p(),
            pid_angle_i: default_pid_ang_i(),
            pid_angle_d: default_pid_ang_d(),
            lpf_velocity_tf: default_lpf_vel_tf(),
            lpf_angle_tf: default_lpf_ang_tf(),
        }
    }
}

/// Validates that `[defaults]` operating limits do not exceed `[safety]` hardware ceilings.
pub fn validate_safety_and_defaults(
    safety: &SafetyLimits,
    defaults: &RuntimeDefaults,
) -> Result<(), String> {
    if defaults.voltage_limit > safety.max_voltage_v {
        return Err(format!(
            "[defaults].voltage_limit ({}) exceeds [safety].max_voltage_v ({})",
            defaults.voltage_limit, safety.max_voltage_v
        ));
    }
    if defaults.current_limit > safety.max_current_a {
        return Err(format!(
            "[defaults].current_limit ({}) exceeds [safety].max_current_a ({})",
            defaults.current_limit, safety.max_current_a
        ));
    }
    if defaults.velocity_limit > safety.max_velocity_rad_s {
        return Err(format!(
            "[defaults].velocity_limit ({}) exceeds [safety].max_velocity_rad_s ({})",
            defaults.velocity_limit, safety.max_velocity_rad_s
        ));
    }
    if let Some(cc) = safety.continuous_current_a {
        if cc > safety.max_current_a {
            return Err(format!(
                "[safety].continuous_current_a ({cc}) exceeds [safety].max_current_a ({})",
                safety.max_current_a
            ));
        }
    }
    Ok(())
}

fn default_gate_driver_type() -> String {
    "generic".to_string()
}

fn default_pwm_frequency_hz() -> u32 {
    24_000
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct GateDriverConfig {
    #[serde(rename = "type", alias = "driver_type", default = "default_gate_driver_type")]
    pub driver_type: String,
    #[serde(default)]
    pub topology: String,
    #[serde(default = "default_pwm_frequency_hz")]
    pub pwm_frequency_hz: u32,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub high_pwm_pin: Vec<PinSpec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub low_pwm_pin: Vec<PinSpec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pwm_pin: Vec<PinSpec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub en_pin: Vec<PinSpec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub dir_pin: Vec<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sleep_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fault_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cs_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spi_bus: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spi_sck_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spi_mosi_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spi_miso_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub current_sense: Option<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub current_adc_pin: Vec<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub csa_gain: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ripropi_ohms: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shunt_ohms: Option<f32>,
}

impl GateDriverConfig {
    /// Returns the effective current-sense topology (`"lowside" | "highside" | "inline" | "none"`).
    pub fn effective_current_sense(&self) -> &str {
        if let Some(cs) = self.current_sense.as_deref() {
            cs
        } else if !self.current_adc_pin.is_empty() {
            "lowside"
        } else {
            "none"
        }
    }

    /// Infers `topology` if omitted (`"half_bridge"` for 3-phase arrays, `"h_bridge"` for 1/2/4-bridge).
    pub fn infer_defaults(&mut self) {
        if self.topology.trim().is_empty() {
            let count = self
                .high_pwm_pin
                .len()
                .max(self.pwm_pin.len());
            self.topology = if count == 3 {
                "half_bridge".to_string()
            } else {
                "h_bridge".to_string()
            };
        }
    }

    /// Validates drive arrays, topology, current-sense fields, and MCU timer assignment.
    pub fn validate(&self, name: &str, mcu: &str) -> Result<(), String> {
        let topo = self.topology.to_ascii_lowercase();
        if topo != "h_bridge" && topo != "half_bridge" {
            return Err(format!(
                "[gate_driver.{name}]: invalid topology '{}' (expected 'h_bridge' or 'half_bridge')",
                self.topology
            ));
        }

        let cs = self.effective_current_sense().to_ascii_lowercase();
        if !matches!(cs.as_str(), "lowside" | "highside" | "inline" | "none") {
            return Err(format!(
                "[gate_driver.{name}]: invalid current_sense '{cs}' (expected 'lowside', 'highside', 'inline', or 'none')"
            ));
        }

        let has_hi_lo = !self.high_pwm_pin.is_empty() || !self.low_pwm_pin.is_empty();
        let has_pwm_en_dir = !self.pwm_pin.is_empty();
        if !has_hi_lo && !has_pwm_en_dir {
            return Err(format!(
                "[gate_driver.{name}]: must specify either high_pwm_pin/low_pwm_pin or pwm_pin (+ en_pin / dir_pin)"
            ));
        }
        if has_hi_lo && self.high_pwm_pin.len() != self.low_pwm_pin.len() {
            return Err(format!(
                "[gate_driver.{name}]: high_pwm_pin ({}) and low_pwm_pin ({}) must have equal lengths",
                self.high_pwm_pin.len(),
                self.low_pwm_pin.len()
            ));
        }
        if !self.en_pin.is_empty() && self.pwm_pin.len() != self.en_pin.len() {
            return Err(format!(
                "[gate_driver.{name}]: pwm_pin ({}) and en_pin ({}) must have equal lengths",
                self.pwm_pin.len(),
                self.en_pin.len()
            ));
        }
        if !self.dir_pin.is_empty() && self.pwm_pin.len() != self.dir_pin.len() {
            return Err(format!(
                "[gate_driver.{name}]: pwm_pin ({}) and dir_pin ({}) must have equal lengths",
                self.pwm_pin.len(),
                self.dir_pin.len()
            ));
        }

        let count = if has_hi_lo {
            self.high_pwm_pin.len()
        } else {
            self.pwm_pin.len()
        };
        if !self.current_adc_pin.is_empty() && self.current_adc_pin.len() > count {
            return Err(format!(
                "[gate_driver.{name}]: current_adc_pin ({}) exceeds bridge/phase count ({count})",
                self.current_adc_pin.len()
            ));
        }

        if mcu.to_ascii_lowercase().starts_with("stm32") {
            if topo == "half_bridge" {
                if has_hi_lo {
                    crate::bsp::timer_solver::solve_half_bridge_6pwm(
                        mcu,
                        &self.high_pwm_pin,
                        &self.low_pwm_pin,
                    )?;
                } else {
                    crate::bsp::timer_solver::solve_half_bridge_3pwm(mcu, &self.pwm_pin)?;
                }
            } else if has_hi_lo {
                crate::bsp::timer_solver::solve_h_bridges(
                    mcu,
                    &self.high_pwm_pin,
                    &self.low_pwm_pin,
                    false,
                )?;
            } else if !self.dir_pin.is_empty() {
                crate::bsp::timer_solver::solve_h_bridges(
                    mcu,
                    &self.pwm_pin,
                    &self.dir_pin,
                    true,
                )?;
            }
        }

        Ok(())
    }
}

fn deserialize_gate_driver_map<'de, D>(
    deserializer: D,
) -> Result<BTreeMap<String, GateDriverConfig>, D::Error>
where
    D: Deserializer<'de>,
{
    let val = serde_json::Value::deserialize(deserializer)?;
    let table = val
        .as_object()
        .ok_or_else(|| serde::de::Error::custom("[gate_driver] must be a section table"))?;
    if table.is_empty() {
        return Err(serde::de::Error::custom("[gate_driver] cannot be empty"));
    }

    let all_tables = table.values().all(|v| v.is_object());
    if all_tables {
        let mut map = BTreeMap::new();
        for (k, v) in table {
            let gd: GateDriverConfig = serde_json::from_value(v.clone())
                .map_err(|e| serde::de::Error::custom(format!("[gate_driver.{k}]: {e}")))?;
            map.insert(k.clone(), gd);
        }
        Ok(map)
    } else {
        let gd: GateDriverConfig = serde_json::from_value(val)
            .map_err(|e| serde::de::Error::custom(format!("[gate_driver]: {e}")))?;
        let mut map = BTreeMap::new();
        map.insert("default".to_string(), gd);
        Ok(map)
    }
}

fn serialize_gate_driver_map<S>(
    map: &BTreeMap<String, GateDriverConfig>,
    serializer: S,
) -> Result<S::Ok, S::Error>
where
    S: Serializer,
{
    if map.len() == 1 {
        if let Some(gd) = map.get("default") {
            return gd.serialize(serializer);
        }
    }
    map.serialize(serializer)
}

/// Named `[sensor.<name>]` instance configuration.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq, Default)]
pub struct SensorInstanceConfig {
    #[serde(rename = "type", default, skip_serializing_if = "Option::is_none")]
    pub sensor_type: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub default: Option<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub supported: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bus: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cs_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mosi_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub clk_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub data_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub address: Option<u8>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub addresses: Vec<u8>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub motor: Option<u8>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mux_channel: Option<u8>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pins: Vec<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub index_pin: Option<PinSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cpr: Option<u32>,
    #[serde(default)]
    pub crc: bool,
}

impl SensorInstanceConfig {
    /// Returns the active sensor type name (`type` or `default`).
    pub fn active_type(&self) -> &str {
        self.sensor_type
            .as_deref()
            .or(self.default.as_deref())
            .unwrap_or("virtual")
    }

    /// Returns the effective CPR, auto-defaulted from the sensor type if omitted.
    pub fn effective_cpr(&self) -> u32 {
        self.cpr
            .unwrap_or_else(|| default_cpr_for_sensor(self.active_type()))
    }

    /// Maps a sensor type string to the `AnySensor` `SensorType` u8 ID.
    pub fn sensor_type_id(name: &str) -> Option<u8> {
        match name.to_ascii_lowercase().as_str() {
            "default" | "default_onboard" | "onboard" => Some(0),
            "as5600" => Some(1),
            "as5048b" => Some(2),
            "mt6701" | "mt6701_ssi" => Some(3),
            "as5047p" | "ma730" => Some(4),
            "qei" | "encoder_qei" | "encoder" | "abz" => Some(5),
            "hall" => Some(6),
            "virtual" => Some(7),
            "tmag5273" => Some(8),
            _ => None,
        }
    }

    /// Returns the `SUPPORTED_SENSORS_MASK` bitmask (`1 << SensorType as u8`) for this sensor.
    pub fn supported_mask(&self) -> u16 {
        if !self.supported.is_empty() {
            let mut mask = 0u16;
            for item in &self.supported {
                if let Some(id) = Self::sensor_type_id(item) {
                    mask |= 1u16 << id;
                }
            }
            mask
        } else if let Some(id) = Self::sensor_type_id(self.active_type()) {
            1u16 << id
        } else {
            0
        }
    }
}

/// Returns the default counts-per-revolution for known magnetic/digital sensors.
pub fn default_cpr_for_sensor(sensor_type: &str) -> u32 {
    match sensor_type.to_ascii_lowercase().as_str() {
        "as5600" => 4096,
        "as5048b" | "mt6701" | "mt6701_ssi" | "as5047p" | "ma730" => 16384,
        "tmag5273" => 65536,
        "hall" => 6,
        _ => 16384,
    }
}

/// Validates all `[sensor.<name>]` instances against `[communication.<name>]` buses.
pub fn validate_sensors(
    sensors: &BTreeMap<String, SensorInstanceConfig>,
    comm: &BTreeMap<String, CommunicationPortConfig>,
) -> Result<(), String> {
    if sensors.is_empty() {
        return Err("At least one [sensor.<name>] section is required".to_string());
    }

    let mut spi_cs_by_bus: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    let mut i2c_addr_by_bus: BTreeMap<String, BTreeSet<(Option<u8>, Option<u8>)>> = BTreeMap::new();
    let mut sensors_per_bus: BTreeMap<String, usize> = BTreeMap::new();

    for (name, s) in sensors {
        if s.sensor_type.is_none() && s.supported.is_empty() {
            return Err(format!(
                "[sensor.{name}]: must specify 'type' or 'supported = [...]' + 'default'"
            ));
        }

        if !s.supported.is_empty() {
            let def = s.default.as_deref().ok_or_else(|| {
                format!("[sensor.{name}]: 'default' is required when 'supported' is specified")
            })?;
            if !s.supported.iter().any(|x| x.eq_ignore_ascii_case(def)) {
                return Err(format!(
                    "[sensor.{name}]: 'default' ({def}) must be listed in 'supported'"
                ));
            }
            for item in &s.supported {
                if SensorInstanceConfig::sensor_type_id(item).is_none() {
                    return Err(format!(
                        "[sensor.{name}]: unsupported sensor variant '{item}' in 'supported'"
                    ));
                }
            }
        } else if let Some(ty) = &s.sensor_type {
            if SensorInstanceConfig::sensor_type_id(ty).is_none() {
                return Err(format!("[sensor.{name}]: unknown sensor type '{ty}'"));
            }
        }

        if let Some(bus_name) = &s.bus {
            *sensors_per_bus.entry(bus_name.clone()).or_insert(0) += 1;
            if let Some(port) = comm.get(bus_name) {
                let role = port.role.to_ascii_lowercase();
                if role != "master" && role != "both" {
                    return Err(format!(
                        "[sensor.{name}]: referenced bus '[communication.{bus_name}]' must have role = \"master\" or \"both\" (found '{role}')"
                    ));
                }
                let proto = port.protocol.to_ascii_lowercase();
                if proto == "spi" {
                    if let Some(cs) = &s.cs_pin {
                        let cs_name = cs.as_pin_name().to_ascii_uppercase();
                        let set = spi_cs_by_bus.entry(bus_name.clone()).or_default();
                        if !set.insert(cs_name.clone()) {
                            return Err(format!(
                                "[sensor.{name}]: duplicate cs_pin '{cs_name}' on shared SPI bus '{bus_name}'"
                            ));
                        }
                    }
                } else if proto == "i2c" || proto == "i3c" {
                    for &cand in &s.addresses {
                        if cand == 0 || cand > 0x7F {
                            return Err(format!(
                                "[sensor.{name}]: invalid 7-bit candidate I2C address 0x{cand:02X}"
                            ));
                        }
                    }
                    if s.address.is_some() || s.addresses.is_empty() {
                        let key = (s.address, s.mux_channel);
                        let set = i2c_addr_by_bus.entry(bus_name.clone()).or_default();
                        if !set.insert(key) {
                            return Err(format!(
                                "[sensor.{name}]: duplicate (address={:?}, mux_channel={:?}) on shared I2C bus '{bus_name}'",
                                s.address, s.mux_channel
                            ));
                        }
                    }
                }
            } else {
                // Inline bus (e.g. "SPI2" or "I2C1"): still validate distinct cs_pin / (address, mux_channel)
                if let Some(cs) = &s.cs_pin {
                    let cs_name = cs.as_pin_name().to_ascii_uppercase();
                    let set = spi_cs_by_bus.entry(bus_name.clone()).or_default();
                    if !set.insert(cs_name.clone()) {
                        return Err(format!(
                            "[sensor.{name}]: duplicate cs_pin '{cs_name}' on bus '{bus_name}'"
                        ));
                    }
                }
                if s.address.is_some() || s.mux_channel.is_some() {
                    let key = (s.address, s.mux_channel);
                    let set = i2c_addr_by_bus.entry(bus_name.clone()).or_default();
                    if !set.insert(key) {
                        return Err(format!(
                            "[sensor.{name}]: duplicate (address={:?}, mux_channel={:?}) on bus '{bus_name}'",
                            s.address, s.mux_channel
                        ));
                    }
                }
            }
        }
    }

    // Ensure every sensor on a shared SPI bus has a distinct cs_pin
    for (bus_name, count) in &sensors_per_bus {
        if *count > 1 {
            let is_spi = comm
                .get(bus_name)
                .map(|p| p.protocol.eq_ignore_ascii_case("spi"))
                .unwrap_or_else(|| bus_name.to_ascii_uppercase().starts_with("SPI"));
            if is_spi {
                let cs_count = spi_cs_by_bus.get(bus_name).map(|s| s.len()).unwrap_or(0);
                if cs_count != *count {
                    return Err(format!(
                        "Shared SPI bus '{bus_name}' has {count} sensors but only {cs_count} distinct cs_pin entries"
                    ));
                }
            }
        }
    }

    Ok(())
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq, Default)]
pub struct BundledAssets {
    pub bootloader_bin: Option<String>,
    pub firmware_bin: Option<String>,
}

/// Unified standalone `bareboot.cfg` schema using the exact same `[board]`, `[memory]`,
/// `[communication <name>]`, and `[bootloader]` sections as `barefoc.cfg`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BarebootCfgConfig {
    pub board: BoardInfo,
    #[serde(default)]
    pub memory: RawMemoryLayout,
    #[serde(default)]
    pub communication: BTreeMap<String, CommunicationPortConfig>,
    #[serde(default)]
    pub bootloader: BootloaderConfig,
}

fn strip_cfg_comment(line: &str) -> &str {
    let mut in_single = false;
    let mut in_double = false;
    let mut prev_ws = true;
    for (idx, ch) in line.char_indices() {
        match ch {
            '\'' if !in_double => {
                in_single = !in_single;
                prev_ws = false;
            }
            '"' if !in_single => {
                in_double = !in_double;
                prev_ws = false;
            }
            '#' | ';' if !in_single && !in_double && prev_ws => {
                return line[..idx].trim_end();
            }
            c if c.is_whitespace() => {
                prev_ws = true;
            }
            _ => {
                prev_ws = false;
            }
        }
    }
    line.trim_end()
}

fn is_cfg_list_key(key: &str) -> bool {
    matches!(
        key,
        "status_leds"
            | "initial_pins"
            | "high_pwm_pin"
            | "low_pwm_pin"
            | "pwm_pin"
            | "en_pin"
            | "dir_pin"
            | "current_adc_pin"
            | "supported"
            | "addresses"
            | "pins"
            | "sensor_map"
    )
}

fn unquote_cfg_token(raw: &str) -> (&str, bool) {
    let s = raw.trim();
    if s.len() >= 2
        && ((s.starts_with('"') && s.ends_with('"')) || (s.starts_with('\'') && s.ends_with('\'')))
    {
        (&s[1..s.len() - 1], true)
    } else {
        (s, false)
    }
}

fn parse_cfg_scalar(raw: &str) -> serde_json::Value {
    let (s, was_quoted) = unquote_cfg_token(raw);
    if was_quoted {
        return serde_json::Value::String(s.to_string());
    }
    if s.eq_ignore_ascii_case("true") || s.eq_ignore_ascii_case("yes") {
        return serde_json::Value::Bool(true);
    }
    if s.eq_ignore_ascii_case("false") || s.eq_ignore_ascii_case("no") {
        return serde_json::Value::Bool(false);
    }
    if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        if !hex.is_empty() {
            if let Ok(v) = u64::from_str_radix(hex, 16) {
                return serde_json::Value::Number(v.into());
            }
        }
    }
    if let Ok(v) = s.parse::<u64>() {
        return serde_json::Value::Number(v.into());
    }
    if let Ok(v) = s.parse::<i64>() {
        return serde_json::Value::Number(v.into());
    }
    if (s.contains('.') || s.contains('e') || s.contains('E')) && !s.is_empty() {
        if let Ok(f) = s.parse::<f64>() {
            if let Some(num) = serde_json::Number::from_f64(f) {
                return serde_json::Value::Number(num);
            }
        }
    }
    serde_json::Value::String(s.to_string())
}

fn parse_cfg_value(key: &str, raw: &str) -> serde_json::Value {
    let trimmed = raw.trim();
    if is_cfg_list_key(key) {
        let inner = trimmed
            .strip_prefix('[')
            .and_then(|s| s.strip_suffix(']'))
            .unwrap_or(trimmed)
            .trim();
        if inner.is_empty() {
            return serde_json::Value::Array(Vec::new());
        }
        let items = inner
            .split(',')
            .map(|part| part.trim())
            .filter(|part| !part.is_empty())
            .map(parse_cfg_scalar)
            .collect();
        serde_json::Value::Array(items)
    } else {
        parse_cfg_scalar(trimmed)
    }
}

fn parse_section_header(header: &str) -> Result<(String, Option<String>), String> {
    let trimmed = header.trim();
    if trimmed.is_empty() {
        return Err("Empty section header `[]`".to_string());
    }
    // Support Klipper `[section name]` and `[section.name]`
    if let Some((sec, name)) = trimmed.split_once(char::is_whitespace) {
        let sec = sec.trim();
        let name = name.trim();
        if sec.is_empty() || name.is_empty() {
            return Err(format!("Invalid section header `[{trimmed}]`"));
        }
        Ok((sec.to_string(), Some(name.to_string())))
    } else if let Some((sec, name)) = trimmed.split_once('.') {
        let sec = sec.trim();
        let name = name.trim();
        if sec.is_empty() || name.is_empty() {
            return Err(format!("Invalid section header `[{trimmed}]`"));
        }
        Ok((sec.to_string(), Some(name.to_string())))
    } else {
        Ok((trimmed.to_string(), None))
    }
}

/// Parses a Klipper-style INI `.cfg` string into a nested JSON object.
pub fn parse_klipper_cfg_to_json(cfg_str: &str) -> Result<serde_json::Value, String> {
    let mut sections: Vec<(String, Option<String>, Vec<(String, String)>)> = Vec::new();

    for (line_idx, raw_line) in cfg_str.lines().enumerate() {
        let line_no = line_idx + 1;
        let stripped = strip_cfg_comment(raw_line);
        let trimmed = stripped.trim();
        if trimmed.is_empty() {
            continue;
        }

        if trimmed.starts_with('[') {
            if !trimmed.ends_with(']') {
                return Err(format!("Line {line_no}: unclosed section header `{trimmed}`"));
            }
            let inner = &trimmed[1..trimmed.len() - 1];
            let (sec, name) = parse_section_header(inner)
                .map_err(|e| format!("Line {line_no}: {e}"))?;
            sections.push((sec, name, Vec::new()));
            continue;
        }

        let is_indented = raw_line.starts_with(' ') || raw_line.starts_with('\t');
        if is_indented && !trimmed.contains(':') {
            let Some((_, _, entries)) = sections.last_mut() else {
                return Err(format!(
                    "Line {line_no}: indented continuation outside of any [section]"
                ));
            };
            let Some((_, prev_val)) = entries.last_mut() else {
                return Err(format!(
                    "Line {line_no}: indented continuation without a preceding `key: value`"
                ));
            };
            if prev_val.is_empty() {
                prev_val.push_str(trimmed);
            } else {
                prev_val.push(' ');
                prev_val.push_str(trimmed);
            }
            continue;
        }

        let Some((_, _, entries)) = sections.last_mut() else {
            return Err(format!(
                "Line {line_no}: key-value pair `{trimmed}` appears outside of any [section]"
            ));
        };

        let Some((k, v)) = trimmed.split_once(':') else {
            return Err(format!(
                "Line {line_no}: expected `key: value` syntax, found `{trimmed}`"
            ));
        };
        let key = k.trim();
        if key.is_empty() {
            return Err(format!("Line {line_no}: empty key name"));
        }
        entries.push((key.to_string(), v.trim().to_string()));
    }

    let mut root = serde_json::Map::new();
    for (sec, name, entries) in sections {
        let mut obj = serde_json::Map::new();
        for (k, v) in entries {
            obj.insert(k.clone(), parse_cfg_value(&k, &v));
        }
        if let Some(sub_name) = name {
            let parent = root
                .entry(sec)
                .or_insert_with(|| serde_json::Value::Object(serde_json::Map::new()));
            let parent_obj = parent.as_object_mut().ok_or_else(|| {
                format!("Section cannot be both unnamed and named (`{sub_name}`)")
            })?;
            parent_obj.insert(sub_name, serde_json::Value::Object(obj));
        } else {
            root.insert(sec, serde_json::Value::Object(obj));
        }
    }

    Ok(serde_json::Value::Object(root))
}

fn format_cfg_scalar(key: &str, val: &serde_json::Value) -> Option<String> {
    match val {
        serde_json::Value::Null => None,
        serde_json::Value::Bool(b) => Some(if *b { "true" } else { "false" }.to_string()),
        serde_json::Value::Number(n) => {
            if let Some(u) = n.as_u64() {
                if matches!(
                    key,
                    "mailbox_address"
                        | "flash_origin"
                        | "ram_origin"
                        | "bootloader_origin"
                        | "app_origin"
                        | "nvm_origin"
                        | "address"
                        | "mux_address"
                ) {
                    return Some(format!("0x{u:X}"));
                }
            }
            Some(n.to_string())
        }
        serde_json::Value::String(s) => {
            let needs_quotes = s.is_empty()
                || s.starts_with(' ')
                || s.ends_with(' ')
                || s.contains(" #")
                || s.contains(" ;")
                || s.starts_with('#')
                || s.starts_with(';');
            if needs_quotes {
                Some(format!("\"{}\"", s.replace('"', "\\\"")))
            } else {
                Some(s.clone())
            }
        }
        serde_json::Value::Array(_) | serde_json::Value::Object(_) => None,
    }
}

fn format_cfg_entry(key: &str, val: &serde_json::Value) -> Option<String> {
    match val {
        serde_json::Value::Array(items) => {
            if items.is_empty() {
                return None;
            }
            let rendered: Vec<String> = items
                .iter()
                .filter_map(|item| format_cfg_scalar(key, item))
                .collect();
            if rendered.is_empty() {
                None
            } else {
                Some(format!("{key}: {}", rendered.join(", ")))
            }
        }
        _ => format_cfg_scalar(key, val).map(|s| format!("{key}: {s}")),
    }
}

fn write_cfg_section(
    out: &mut String,
    header: &str,
    obj: &serde_json::Map<String, serde_json::Value>,
) {
    let mut lines = Vec::new();
    for (k, v) in obj {
        if let Some(line) = format_cfg_entry(k, v) {
            lines.push(line);
        }
    }
    if lines.is_empty() {
        return;
    }
    if !out.is_empty() {
        out.push('\n');
    }
    out.push_str(&format!("[{header}]\n"));
    for line in lines {
        out.push_str(&line);
        out.push('\n');
    }
}

fn serialize_json_to_klipper_cfg(root: &serde_json::Value) -> Result<String, String> {
    let obj = root
        .as_object()
        .ok_or_else(|| "Top-level config must be an object".to_string())?;
    let mut out = String::new();

    let ordered_sections = [
        "board",
        "memory",
        "communication",
        "bootloader",
        "safety",
        "defaults",
        "kinematics",
        "gate_driver",
        "sensor",
        "assets",
    ];

    for sec_name in ordered_sections {
        let Some(sec_val) = obj.get(sec_name) else {
            continue;
        };
        let Some(sec_obj) = sec_val.as_object() else {
            continue;
        };
        if sec_obj.is_empty() {
            continue;
        }
        let is_named_map = matches!(sec_name, "communication" | "sensor")
            || (sec_name == "gate_driver" && sec_obj.values().all(|v| v.is_object()));
        if is_named_map {
            for (sub_name, sub_val) in sec_obj {
                if let Some(sub_obj) = sub_val.as_object() {
                    write_cfg_section(&mut out, &format!("{sec_name} {sub_name}"), sub_obj);
                }
            }
        } else {
            write_cfg_section(&mut out, sec_name, sec_obj);
        }
    }

    Ok(out)
}

pub fn parse_barefoc_cfg(cfg_str: &str) -> Result<BarefocBoardConfig, String> {
    let json_val = parse_klipper_cfg_to_json(cfg_str)
        .map_err(|e| format!("Failed to parse barefoc.cfg: {e}"))?;
    let mut raw: RawBarefocBoardConfig = serde_json::from_value(json_val)
        .map_err(|e| format!("Failed to decode barefoc.cfg: {e}"))?;

    raw.board.apply_mcu_defaults();

    for (name, port) in raw.communication.iter_mut() {
        port.infer_from_key(name);
    }

    for (name, gd) in raw.gate_driver.iter_mut() {
        gd.infer_defaults();
        gd.validate(name, &raw.board.mcu)?;
    }

    for sensor in raw.sensor.values_mut() {
        if sensor.cpr.is_none() {
            sensor.cpr = Some(sensor.effective_cpr());
        }
        if sensor.active_type().eq_ignore_ascii_case("tmag5273")
            && sensor.address.is_none()
            && sensor.addresses.is_empty()
        {
            sensor.addresses = vec![0x35, 0x22, 0x78, 0x44];
        }
    }

    validate_communication_ports(&raw.communication)?;
    validate_sensors(&raw.sensor, &raw.communication)?;
    validate_safety_and_defaults(&raw.safety, &raw.defaults)?;

    let memory = MemoryLayout::derive(&raw.board, &raw.bootloader, &raw.memory);
    Ok(BarefocBoardConfig {
        board: raw.board,
        memory,
        communication: raw.communication,
        bootloader: raw.bootloader,
        safety: raw.safety,
        defaults: raw.defaults,
        kinematics: raw.kinematics,
        gate_driver: raw.gate_driver,
        sensor: raw.sensor,
        assets: raw.assets,
    })
}

pub fn serialize_barefoc_cfg(config: &BarefocBoardConfig) -> Result<String, String> {
    let val = serde_json::to_value(config)
        .map_err(|e| format!("Failed to serialize barefoc.cfg: {e}"))?;
    serialize_json_to_klipper_cfg(&val)
}

pub fn parse_bareboot_cfg(cfg_str: &str) -> Result<BarebootCfgConfig, String> {
    let json_val = parse_klipper_cfg_to_json(cfg_str)
        .map_err(|e| format!("Failed to parse bareboot.cfg: {e}"))?;
    let mut cfg: BarebootCfgConfig = serde_json::from_value(json_val)
        .map_err(|e| format!("Failed to decode bareboot.cfg: {e}"))?;
    cfg.board.apply_mcu_defaults();
    for (name, port) in cfg.communication.iter_mut() {
        port.infer_from_key(name);
    }
    validate_communication_ports(&cfg.communication)?;
    Ok(cfg)
}

pub fn serialize_bareboot_cfg(config: &BarebootCfgConfig) -> Result<String, String> {
    let val = serde_json::to_value(config)
        .map_err(|e| format!("Failed to serialize bareboot.cfg: {e}"))?;
    serialize_json_to_klipper_cfg(&val)
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE_MINIATA_CFG: &str = r#"
# Sample Miniata configuration
[board]
name: miniata-stm32h5
description: Miniata Ultra-Compact Integrated FOC Actuator (STM32H503KB)
mcu: stm32h503kbu6

[communication uart1]
bootloader: true
tx_pin: PB6
rx_pin: PB7
bitrate: 250000

[bootloader]
type: katapult
mailbox_address: 0x20007FF8

[safety]
max_voltage_v: 12.6
max_current_a: 5.0
max_velocity_rad_s: 200.0
temp_limit_mosfet_c: 85.0

[defaults]
node_id: 1
pole_pairs: 7
voltage_limit: 6.0
current_limit: 2.0
velocity_limit: 100.0
pid_velocity_p: 0.25
pid_velocity_i: 3.5
pid_velocity_d: 0.001
pid_velocity_output_ramp: 100.0
pid_angle_p: 25.0
pid_angle_i: 0.0
pid_angle_d: 0.05
lpf_velocity_tf: 0.015
lpf_angle_tf: 0.0

[gate_driver]
type: drv8311
topology: half_bridge
pwm_pin: PB5, PA9, PA8
en_pin: PB1, PB0, PA7
sleep_pin: PB15
fault_pin: ^!PB12

[sensor motor]
type: mt6701_ssi
bus: SPI2

[assets]
bootloader_bin: katapult_uart.bin
firmware_bin: firmware_miniata.bin
"#;

    #[test]
    fn parse_pin_modifiers() {
        let p1 = PinSpec::parse("^!PB12");
        assert_eq!(p1.pin, "PB12");
        assert!(p1.inverted);
        assert_eq!(p1.pull, PinPull::Up);
        assert_eq!(p1.to_klipper_string(), "^!PB12");

        let p2 = PinSpec::parse("!^PA9");
        assert_eq!(p2.pin, "PA9");
        assert!(p2.inverted);
        assert_eq!(p2.pull, PinPull::Up);

        let p3 = PinSpec::parse("~PB1");
        assert_eq!(p3.pin, "PB1");
        assert!(!p3.inverted);
        assert_eq!(p3.pull, PinPull::Down);

        let p4 = PinSpec::parse("PB5");
        assert_eq!(p4.pin, "PB5");
        assert!(!p4.inverted);
        assert_eq!(p4.pull, PinPull::None);
    }

    #[test]
    fn parse_sample_miniata() {
        let config = parse_barefoc_cfg(SAMPLE_MINIATA_CFG).expect("Valid miniata cfg");
        assert_eq!(config.board.name, "miniata-stm32h5");
        assert_eq!(config.board.mcu, "stm32h503kbu6");
        assert_eq!(config.board.family, "stm32h5");
        assert_eq!(config.board.system_clock_hz, 250_000_000);
        assert_eq!(config.memory.app_origin, 0x08002000);
        assert_eq!(config.bootloader.bootloader_type, "katapult");
        let (host_name, host) = config.primary_host_port().unwrap();
        assert_eq!(host_name, "uart1");
        assert_eq!(host.protocol, "uart");
        assert_eq!(host.peripheral.as_deref(), Some("USART1"));
        assert_eq!(host.bitrate, Some(250000));
        assert!(host.bootloader);
        assert_eq!(config.safety.max_voltage_v, 12.6);
        assert_eq!(config.defaults.voltage_limit, 6.0);
        assert_eq!(config.defaults.pole_pairs, 7);
        let (_, gd) = config.primary_gate_driver().unwrap();
        assert_eq!(gd.driver_type, "drv8311");
        assert_eq!(gd.topology, "half_bridge");
        assert_eq!(gd.pwm_frequency_hz, 24000);
        assert_eq!(gd.fault_pin.as_ref().unwrap().pin, "PB12");
        assert!(gd.fault_pin.as_ref().unwrap().inverted);
        assert_eq!(gd.fault_pin.as_ref().unwrap().pull, PinPull::Up);
        let motor_sensor = &config.sensor["motor"];
        assert_eq!(motor_sensor.active_type(), "mt6701_ssi");
        assert_eq!(motor_sensor.effective_cpr(), 16384);

        let serialized = serialize_barefoc_cfg(&config).expect("Serialize cfg");
        assert!(serialized.contains("[communication uart1]"));
        assert!(serialized.contains("pwm_pin: PB5, PA9, PA8"));
        let reloaded = parse_barefoc_cfg(&serialized).expect("Reload cfg");
        assert_eq!(config, reloaded);
    }

    #[test]
    fn parse_klipper_comments_multiline_and_yes_no() {
        let cfg_str = r#"
; Semicolon header comment
[board]
name: test-board # inline comment
description: Motor Driver, Rev 2 ; comma in description
mcu: stm32g431cbu6
status_leds: PC6

[communication fdcan1]
bootloader: yes
tx_pin: PB9
rx_pin: PB8
bitrate: 1000000

[bootloader]
enabled: no

[gate_driver]
type: drv8316
topology: half_bridge
high_pwm_pin:
    PA10,
    PA9,
    PA8
low_pwm_pin: PB15, PB14, PB13

[sensor motor]
type: mt6701
bus: SPI1
cs_pin: !PA4
"#;
        let cfg = parse_barefoc_cfg(cfg_str).expect("Klipper features should parse");
        assert_eq!(cfg.board.name, "test-board");
        assert_eq!(cfg.board.description, "Motor Driver, Rev 2");
        assert_eq!(cfg.board.status_leds.len(), 1);
        assert_eq!(cfg.board.status_leds[0].pin, "PC6");
        assert!(cfg.communication["fdcan1"].bootloader);
        assert!(!cfg.bootloader.enabled);
        let (_, gd) = cfg.primary_gate_driver().unwrap();
        assert_eq!(gd.high_pwm_pin.len(), 3);
    }

    #[test]
    fn parse_four_channel_h_bridge_and_named_gate_drivers() {
        let fish_cfg = r#"
[board]
name: fishyservo-stm32h5
description: FishyServo
mcu: stm32h503kbu6

[communication i3c2]
bootloader: true
scl_pin: PB3
sda_pin: PB4
bitrate: 1000000
address: 0x40

[communication i2c1]
role: master
scl_pin: PB6
sda_pin: PB7
mux: tca9548a
mux_address: 0x70

[bootloader]
type: bareboot
mailbox_address: 0x20007FE0

[safety]
max_voltage_v: 6.0
max_current_a: 2.0
max_velocity_rad_s: 50.0

[defaults]
voltage_limit: 5.0
current_limit: 1.0
velocity_limit: 50.0

[kinematics]
topology: four_1dof
sensor_map: 0, 1, 2, 3

[gate_driver]
type: drv8411a
topology: h_bridge
high_pwm_pin: PA9, PA8, PA6, PA15
low_pwm_pin: PB0, PB15, PA7, PB5
current_sense: lowside
current_adc_pin: PA5, PA3, PA4, PA2
ripropi_ohms: 1000.0

[sensor s0]
type: tmag5273
bus: i2c1
mux_channel: 0

[sensor s1]
type: tmag5273
bus: i2c1
mux_channel: 1
"#;
        let cfg = parse_barefoc_cfg(fish_cfg).expect("Array H-bridge board");
        let (_, gd) = cfg.primary_gate_driver().unwrap();
        assert_eq!(gd.topology, "h_bridge");
        assert_eq!(gd.high_pwm_pin.len(), 4);
        assert_eq!(gd.effective_current_sense(), "lowside");
        assert_eq!(cfg.communication["i3c2"].protocol, "i3c");
        assert_eq!(cfg.communication["i3c2"].peripheral.as_deref(), Some("I3C2"));
        assert_eq!(cfg.communication["i2c1"].protocol, "i2c");
        assert_eq!(cfg.communication["i2c1"].peripheral.as_deref(), Some("I2C1"));
        assert_eq!(cfg.sensor["s0"].effective_cpr(), 65536);
        assert_eq!(cfg.sensor["s0"].addresses, vec![0x35, 0x22, 0x78, 0x44]);
        assert_eq!(cfg.kinematics.topology, "four_1dof");

        // Also test named multi-driver [gate_driver <name>] with generic default
        let multi_cfg = r#"
[board]
name: dual-generic
mcu: stm32h503kbu6

[gate_driver drv_a]
topology: h_bridge
high_pwm_pin: PA9
low_pwm_pin: PB0

[gate_driver drv_b]
topology: h_bridge
high_pwm_pin: PA8
low_pwm_pin: PB15

[sensor s0]
type: virtual
"#;
        let multi = parse_barefoc_cfg(multi_cfg).expect("Named multi-driver board");
        assert_eq!(multi.gate_driver.len(), 2);
        assert_eq!(multi.gate_driver["drv_a"].driver_type, "generic");
        assert_eq!(multi.gate_driver["drv_b"].driver_type, "generic");
    }

    #[test]
    fn reject_shared_pin_dual_bootloader_transports() {
        let cfg_str = r#"
[board]
mcu: stm32h503kbu6

[communication uart1]
bootloader: true
tx_pin: PB6
rx_pin: PB7
bitrate: 250000

[communication i2c1]
bootloader: true
scl_pin: PB6
sda_pin: PB7
address: 0x30
"#;
        let err = parse_bareboot_cfg(cfg_str).unwrap_err();
        assert!(err.contains("Pin conflict"), "Expected pin conflict error, got: {err}");
    }

    #[test]
    fn allow_distinct_pin_multi_bootloader_transports() {
        let cfg_str = r#"
[board]
mcu: stm32h503kbu6

[communication fdcan1]
bootloader: true
tx_pin: PB9
rx_pin: PB8
bitrate: 1000000

[communication uart1]
bootloader: true
tx_pin: PA2
rx_pin: PA3
bitrate: 250000
"#;
        let cfg = parse_bareboot_cfg(cfg_str).expect("Distinct-pin bootloader ports should succeed");
        assert_eq!(cfg.communication.len(), 2);
    }

    #[test]
    fn reject_bootloader_on_master_role() {
        let cfg_str = r#"
[board]
mcu: stm32h503kbu6

[communication spi1]
role: master
bootloader: true
sck_pin: PB13
"#;
        let err = parse_bareboot_cfg(cfg_str).unwrap_err();
        assert!(err.contains("bootloader = true"), "got: {err}");
    }

    #[test]
    fn reject_async_without_bitrate() {
        let cfg_str = r#"
[board]
mcu: stm32h503kbu6

[communication uart1]
tx_pin: PA2
rx_pin: PA3
"#;
        let err = parse_bareboot_cfg(cfg_str).unwrap_err();
        assert!(err.contains("bitrate is required"), "got: {err}");
    }

    #[test]
    fn shared_spi_bus_distinct_and_duplicate_cs() {
        let valid = SAMPLE_MINIATA_CFG.replace(
            "[sensor motor]\ntype: mt6701_ssi\nbus: SPI2",
            r#"[communication spi2]
role: master
sck_pin: PB13
miso_pin: PB14

[sensor motor]
type: mt6701_ssi
bus: spi2
cs_pin: !PB12

[sensor joint]
type: as5047p
bus: spi2
cs_pin: !PA15"#,
        );
        let cfg = parse_barefoc_cfg(&valid).expect("Distinct CS pins should pass");
        assert_eq!(cfg.sensor.len(), 2);

        let dup = valid.replace("cs_pin: !PA15", "cs_pin: !PB12");
        let err = parse_barefoc_cfg(&dup).unwrap_err();
        assert!(err.contains("duplicate cs_pin"), "got: {err}");
    }

    #[test]
    fn runtime_selectable_external_sensor_mask() {
        let ext = SAMPLE_MINIATA_CFG.replace(
            "[sensor motor]\ntype: mt6701_ssi\nbus: SPI2",
            r#"[sensor ext0]
default: mt6701
supported: mt6701, as5047p, virtual
bus: SPI2
cs_pin: !PA4"#,
        );
        let cfg = parse_barefoc_cfg(&ext).expect("Runtime-selectable ext0 should pass");
        let expected = (1u16 << 3) | (1u16 << 4) | (1u16 << 7);
        assert_eq!(cfg.supported_sensors_mask(), expected);
    }

    #[test]
    fn reject_defaults_exceeding_safety() {
        let bad = SAMPLE_MINIATA_CFG.replace("current_limit: 2.0", "current_limit: 6.0");
        let err = parse_barefoc_cfg(&bad).unwrap_err();
        assert!(err.contains("exceeds [safety].max_current_a"), "got: {err}");
    }

    #[test]
    fn parse_unified_bareboot_cfg() {
        let cfg_str = r#"
[board]
mcu: stm32h503kbu6
initial_pins: !PA9, ^PB12

[memory]
flash_origin: 0x08000000
flash_size: 131072
app_origin: 0x08004000

[communication i3c2]
bootloader: true
address: 0x40
bitrate: 1000000

[bootloader]
enabled: true
type: bareboot
boot_window_ms: 250
preserve_nvm: true
status_led: !PA1
"#;
        let cfg = parse_bareboot_cfg(cfg_str).expect("Unified bareboot.cfg");
        assert_eq!(cfg.board.mcu, "stm32h503kbu6");
        assert_eq!(cfg.memory.app_origin, Some(0x08004000));
        assert_eq!(cfg.communication["i3c2"].address, Some(0x40));
        assert_eq!(cfg.board.initial_pins.len(), 2);
        assert!(cfg.board.initial_pins[0].inverted);
        assert_eq!(cfg.bootloader.status_led.as_deref(), Some("!PA1"));

        let serialized = serialize_bareboot_cfg(&cfg).expect("Serialize bareboot.cfg");
        assert!(serialized.contains("[communication i3c2]"));
        let reloaded = parse_bareboot_cfg(&serialized).expect("Reload bareboot.cfg");
        assert_eq!(cfg, reloaded);
    }

    #[test]
    fn resolved_initial_pins_auto_derives_and_merges_overrides() {
        let cfg = parse_barefoc_cfg(SAMPLE_MINIATA_CFG).expect("Valid miniata cfg");
        let resolved = cfg.resolved_initial_pins();
        let klipper: Vec<String> = resolved.iter().map(|r| r.spec.to_klipper_string()).collect();
        assert_eq!(
            klipper,
            vec!["!PB15", "!PB1", "!PB0", "!PA7", "!PB5", "!PA9", "!PA8"]
        );
        assert!(resolved
            .iter()
            .all(|r| matches!(r.source, SafePinSource::Derived(_))));

        let overridden_cfg = SAMPLE_MINIATA_CFG.replace(
            "mcu: stm32h503kbu6",
            "mcu: stm32h503kbu6\ninitial_pins: PB15, ^!PC13",
        );
        let cfg2 = parse_barefoc_cfg(&overridden_cfg).expect("Overridden cfg");
        let resolved2 = cfg2.resolved_initial_pins();
        assert_eq!(resolved2[0].spec.to_klipper_string(), "PB15");
        assert_eq!(resolved2[0].source, SafePinSource::Explicit);
        assert_eq!(resolved2.last().unwrap().spec.to_klipper_string(), "^!PC13");
        assert_eq!(resolved2.last().unwrap().source, SafePinSource::Explicit);
    }
}
