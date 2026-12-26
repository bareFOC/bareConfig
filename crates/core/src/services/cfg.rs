//! Board `.cfg` parsing, validation, static GPIO pin-conflict checking, and TOML section patching.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::bsp::driver_pool::{motor_type_short_name, DriverResourcePool};
use crate::bsp::schema::{parse_bareboot_cfg, parse_barefoc_cfg, BarefocBoardConfig};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PinAssignment {
    pub pin: String,
    pub section: String,
    pub key: String,
    pub shared_bus: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PinConflict {
    pub pin: String,
    pub owners: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PinCheckReport {
    pub valid: bool,
    pub total_assignments: usize,
    pub unique_pins: usize,
    pub conflicts: Vec<PinConflict>,
    pub assignments: Vec<PinAssignment>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BoardCfgSummary {
    pub cfg_type: String,
    pub valid: bool,
    pub board_name: String,
    pub description: String,
    pub mcu: String,
    pub family: String,
    pub system_clock_hz: u32,
    pub flash_size: u32,
    pub ram_size: u32,
    pub app_origin: String,
    pub total_half_bridges: usize,
    pub driver_stages: usize,
    pub sensor_ports: usize,
    pub comm_ports: Vec<String>,
    pub supported_motor_types: Vec<String>,
    pub pin_conflicts: usize,
}

/// Normalizes a GPIO pin name (e.g. `"PA8"`, `"P0.12"`, `"GPIO14"`). Returns `None` for non-pin strings.
pub fn normalize_pin_name(raw: &str) -> Option<String> {
    let trimmed = raw.trim().trim_matches('"').trim_matches('\'');
    if trimmed.is_empty() || trimmed.eq_ignore_ascii_case("none") || trimmed.eq_ignore_ascii_case("auto") {
        return None;
    }
    let upper = trimmed.to_ascii_uppercase();
    // STM32 / CH32 / PY32: PA0..PK15
    if upper.len() >= 3
        && upper.starts_with('P')
        && upper.as_bytes()[1].is_ascii_alphabetic()
        && upper[2..].chars().all(|c| c.is_ascii_digit())
    {
        return Some(upper);
    }
    // nRF52: P0.12 / P1.04
    if upper.starts_with("P0.") || upper.starts_with("P1.") {
        if upper[3..].chars().all(|c| c.is_ascii_digit()) && !upper[3..].is_empty() {
            return Some(upper);
        }
    }
    // RP2040/RP2350/ESP32: GP0..GP29, GPIO0..GPIO48
    if let Some(rest) = upper.strip_prefix("GPIO").or_else(|| upper.strip_prefix("GP")) {
        if !rest.is_empty() && rest.chars().all(|c| c.is_ascii_digit()) {
            return Some(format!("GP{rest}"));
        }
    }
    None
}

fn is_pin_like_key(key: &str) -> bool {
    let k = key.to_ascii_lowercase();
    k == "pin"
        || k.ends_with("_pin")
        || k.starts_with("pin_")
        || matches!(
            k.as_str(),
            "tx" | "rx"
                | "sda"
                | "scl"
                | "sck"
                | "mosi"
                | "miso"
                | "cs"
                | "nss"
                | "swdio"
                | "swclk"
                | "in1"
                | "in2"
                | "in3"
                | "in4"
                | "inh_a"
                | "inh_b"
                | "inh_c"
                | "inl_a"
                | "inl_b"
                | "inl_c"
                | "en"
                | "nsleep"
                | "nfault"
                | "step"
                | "dir"
                | "led"
                | "btn"
        )
}

fn is_shared_bus_assignment(section: &str, key: &str) -> bool {
    let sec = section.to_ascii_lowercase();
    let k = key.to_ascii_lowercase();
    let is_bus_signal = matches!(k.as_str(), "sda" | "scl" | "sck" | "mosi" | "miso" | "tx" | "rx");
    is_bus_signal && (sec.contains("i2c") || sec.contains("i3c") || sec.contains("spi") || sec.contains("bus") || sec.contains("sensor"))
}

/// Scans a `.cfg` TOML document for GPIO pin assignments and detects non-shared pin collisions.
pub fn check_cfg_pins(raw_cfg: &str) -> PinCheckReport {
    let mut assignments = Vec::new();
    let mut current_section = "root".to_string();

    for raw_line in raw_cfg.lines() {
        let line = raw_line.split('#').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        if line.starts_with('[') && line.ends_with(']') {
            current_section = line
                .trim_start_matches('[')
                .trim_end_matches(']')
                .trim()
                .to_string();
            continue;
        }
        let Some((lhs, rhs)) = line.split_once('=') else {
            continue;
        };
        let key = lhs.trim();
        let val = rhs.trim();

        // Direct pin string (`sda = "PB7"`)
        if is_pin_like_key(key) {
            if let Some(pin) = normalize_pin_name(val) {
                assignments.push(PinAssignment {
                    pin,
                    section: current_section.clone(),
                    key: key.to_string(),
                    shared_bus: is_shared_bus_assignment(&current_section, key),
                });
                continue;
            }
        }

        // Inline table (`{ pin = "PA8", af = 1 }` or array of pins `["PA8", "PA9"]`)
        if val.starts_with('{') && val.ends_with('}') {
            let inner = &val[1..val.len() - 1];
            for pair in inner.split(',') {
                if let Some((ik, iv)) = pair.split_once('=') {
                    let ik = ik.trim();
                    if is_pin_like_key(ik) {
                        if let Some(pin) = normalize_pin_name(iv) {
                            let full_key = format!("{key}.{ik}");
                            assignments.push(PinAssignment {
                                pin,
                                section: current_section.clone(),
                                key: full_key,
                                shared_bus: is_shared_bus_assignment(&current_section, ik),
                            });
                        }
                    }
                }
            }
        } else if val.starts_with('[') && val.ends_with(']') && is_pin_like_key(key) {
            let inner = &val[1..val.len() - 1];
            for (idx, item) in inner.split(',').enumerate() {
                if let Some(pin) = normalize_pin_name(item) {
                    assignments.push(PinAssignment {
                        pin,
                        section: current_section.clone(),
                        key: format!("{key}[{idx}]"),
                        shared_bus: is_shared_bus_assignment(&current_section, key),
                    });
                }
            }
        }
    }

    let mut by_pin: BTreeMap<String, Vec<&PinAssignment>> = BTreeMap::new();
    for a in &assignments {
        by_pin.entry(a.pin.clone()).or_default().push(a);
    }

    let mut conflicts = Vec::new();
    for (pin, list) in &by_pin {
        if list.len() > 1 {
            let all_shared = list.iter().all(|a| a.shared_bus);
            if !all_shared {
                let owners = list
                    .iter()
                    .map(|a| format!("[{}].{}", a.section, a.key))
                    .collect();
                conflicts.push(PinConflict {
                    pin: pin.clone(),
                    owners,
                });
            }
        }
    }

    PinCheckReport {
        valid: conflicts.is_empty(),
        total_assignments: assignments.len(),
        unique_pins: by_pin.len(),
        conflicts,
        assignments,
    }
}

/// Validates either a BareFOC or BareBoot `.cfg` string via `bare-bsp`.
pub fn validate_cfg_text(raw_cfg: &str) -> Result<BoardCfgSummary, String> {
    let pin_report = check_cfg_pins(raw_cfg);
    if raw_cfg.contains("[bareboot]")
        || (raw_cfg.contains("boot_window_ms") && !raw_cfg.contains("[motor_driver"))
    {
        let cfg = parse_bareboot_cfg(raw_cfg).map_err(|e| format!("BareBoot parse error: {e}"))?;
        return Ok(BoardCfgSummary {
            cfg_type: "bareboot".to_string(),
            valid: true,
            board_name: cfg.board.family.clone(),
            description: String::new(),
            mcu: cfg.board.mcu.clone(),
            family: cfg.board.family.clone(),
            system_clock_hz: cfg.board.system_clock_hz,
            flash_size: cfg.memory.flash_size.unwrap_or(0),
            ram_size: 0,
            app_origin: "0x00000000".to_string(),
            total_half_bridges: 0,
            driver_stages: 0,
            sensor_ports: 0,
            comm_ports: Vec::new(),
            supported_motor_types: Vec::new(),
            pin_conflicts: pin_report.conflicts.len(),
        });
    }

    let cfg = parse_barefoc_cfg(raw_cfg).map_err(|e| format!("BareFOC parse error: {e}"))?;
    Ok(summarize_board_cfg(&cfg, pin_report.conflicts.len()))
}

pub fn summarize_board_cfg(cfg: &BarefocBoardConfig, pin_conflicts: usize) -> BoardCfgSummary {
    let pool = DriverResourcePool::from_board_config(cfg);
    let total_half_bridges: usize = pool
        .stages
        .iter()
        .map(|s| s.total_half_bridges as usize)
        .sum();
    let comm_ports: Vec<String> = cfg.communication.keys().cloned().collect();
    let supported_motor_types = pool
        .supported_motor_types()
        .into_iter()
        .map(|t| motor_type_short_name(t).to_string())
        .collect();

    BoardCfgSummary {
        cfg_type: "barefoc".to_string(),
        valid: true,
        board_name: cfg.board.name.clone(),
        description: cfg.board.description.clone(),
        mcu: cfg.board.mcu.clone(),
        family: cfg.board.family.clone(),
        system_clock_hz: cfg.board.system_clock_hz,
        flash_size: cfg.memory.flash_size,
        ram_size: cfg.memory.ram_size,
        app_origin: format!("0x{:08X}", cfg.memory.app_origin),
        total_half_bridges,
        driver_stages: pool.stages.len(),
        sensor_ports: cfg.sensor.len(),
        comm_ports,
        supported_motor_types,
        pin_conflicts,
    }
}

/// Patches (or inserts) a `key: value` (or `key = value`) entry under `[section]` in a `.cfg` document.
pub fn patch_cfg_section_key(
    raw_cfg: &str,
    section: &str,
    key: &str,
    value_literal: &str,
) -> String {
    let target_header = format!("[{}]", section.trim());
    let mut lines: Vec<String> = raw_cfg.lines().map(ToString::to_string).collect();
    let uses_equals = raw_cfg
        .lines()
        .map(str::trim)
        .filter(|l| !l.is_empty() && !l.starts_with('#') && !l.starts_with('['))
        .any(|l| l.contains('=') && !l.contains(':'));
    let sep = if uses_equals { " = " } else { ": " };

    let mut in_section = false;
    let mut found_section = false;
    let mut insert_idx = lines.len();

    for (idx, line) in lines.iter_mut().enumerate() {
        let trimmed = line.trim();
        if trimmed.starts_with('[') && trimmed.ends_with(']') {
            if in_section {
                insert_idx = idx;
                break;
            }
            if trimmed == target_header {
                in_section = true;
                found_section = true;
                insert_idx = idx + 1;
            }
            continue;
        }
        if in_section {
            if !trimmed.is_empty() && !trimmed.starts_with('#') {
                insert_idx = idx + 1;
            }
            let split = trimmed
                .split_once(':')
                .map(|(k, _)| (k, ": "))
                .or_else(|| trimmed.split_once('=').map(|(k, _)| (k, " = ")));
            if let Some((lhs, line_sep)) = split {
                if lhs.trim() == key.trim() {
                    *line = format!("{}{}{}", key.trim(), line_sep, value_literal.trim());
                    return lines.join("\n") + "\n";
                }
            }
        }
    }

    if found_section {
        lines.insert(
            insert_idx,
            format!("{}{}{}", key.trim(), sep, value_literal.trim()),
        );
    } else {
        if !lines.is_empty() && !lines.last().is_some_and(|l| l.is_empty()) {
            lines.push(String::new());
        }
        lines.push(target_header);
        lines.push(format!("{}{}{}", key.trim(), sep, value_literal.trim()));
    }

    lines.join("\n") + "\n"
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bsp::samples::DEFAULT_MINIATA_SAMPLE;

    #[test]
    fn miniata_sample_has_zero_pin_conflicts_and_patches_cleanly() {
        let summary = validate_cfg_text(DEFAULT_MINIATA_SAMPLE).unwrap();
        assert!(summary.valid);
        assert_eq!(summary.pin_conflicts, 0);

        let patched = patch_cfg_section_key(DEFAULT_MINIATA_SAMPLE, "defaults", "pole_pairs", "11");
        let parsed = parse_barefoc_cfg(&patched).unwrap();
        assert_eq!(parsed.defaults.pole_pairs, 11);
    }

    #[test]
    fn detects_duplicate_pin_collision() {
        let bad = r#"
[motor_driver.0]
inh_a = "PA8"
inh_b = "PA9"
[status]
led_pin = "PA8"
"#;
        let report = check_cfg_pins(bad);
        assert!(!report.valid);
        assert_eq!(report.conflicts.len(), 1);
        assert_eq!(report.conflicts[0].pin, "PA8");
    }
}
