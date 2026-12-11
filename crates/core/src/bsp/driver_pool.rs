//! Automatic motor-driver resource pool & half-bridge allocator.
//!
//! Abstracts physical driver ICs (`DRV8411A`, `DRV8311`, `TMC2209`, etc.) and
//! per-stage half-bridge math behind logical motors (`BLDC`, `DC`, `Stepper`)
//! and clean wiring port labels (`Port A`, `Port B`, `Port A+B`, `Port 1`, ...).
//!
//! Pure domain logic with zero `egui` dependencies so it can be deterministically
//! unit-tested and shared across GUI, CLI, and MCP frontends.

use bare_bsp::schema::BarefocBoardConfig;
use bare_bsp::{fallback_half_bridge_count, lookup_driver_preset};

use crate::engine::registers::{self, MotorType};

/// Maximum logical motor slots supported by the BareFOC register control table (`M0..M3`).
pub const MAX_LOGICAL_MOTORS: usize = 4;

/// Short user-facing display label for a motor type (never exposes driver IC names).
pub fn motor_type_short_name(ty: MotorType) -> &'static str {
    match ty {
        MotorType::Bldc => "BLDC",
        MotorType::Dc => "DC",
        MotorType::Stepper => "Stepper",
        MotorType::None => "Unassigned",
    }
}

/// A single physical power stage on the board (either a full multi-half-bridge
/// IC like a 4-HB `DRV8411A`, a split 2-HB `h_bridge` block like FishyServo's
/// `m0..m3`, a 3-HB `DRV8311` stage, or an indexed `STEP/DIR` stepper driver).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DriverStageResource {
    /// 0-based stage index within the board's `DriverResourcePool`.
    pub stage_idx: usize,
    /// Config section name (e.g. `"m0"`, `"dc0"`, `"bldc0"`, `"default"`).
    pub cfg_name: String,
    /// Driver IC identifier (e.g. `"drv8411a"`, `"drv8311"`, `"tmc2209"`).
    /// Tucked away inside the collapsed Hardware Mapping disclosure.
    pub driver_ic: String,
    /// Bitmask of `MotorType::bit()` values supported by this physical stage.
    pub capable_motor_mask: u16,
    /// Total half-bridges available on this stage (`0` for indexed STEP/DIR drivers).
    pub total_half_bridges: u8,
    /// Whether this stage uses an indexed STEP/DIR interface (`total_half_bridges == 0`).
    pub is_indexed_stepper: bool,
    /// Whether this stage has per-phase current shunts (true for FOC drivers like DRV8311).
    pub has_per_phase_shunts: bool,
    /// Whether the firmware allows runtime motor-type reconfiguration on this stage.
    pub runtime_configurable: bool,
    /// Configured PWM carrier frequency in Hz.
    pub pwm_frequency_hz: u32,
    /// Preferred initial motor type inferred from the board `.cfg` or preset.
    pub preferred_motor_type: MotorType,
}

impl DriverStageResource {
    /// Returns `true` if this stage can ever drive `motor_type` when empty.
    pub fn supports(&self, motor_type: MotorType) -> bool {
        if motor_type == MotorType::None {
            return false;
        }
        if (self.capable_motor_mask & motor_type.bit()) == 0 {
            return false;
        }
        if self.is_indexed_stepper {
            return motor_type == MotorType::Stepper;
        }
        let need = motor_type.half_bridge_claim();
        need > 0 && need <= self.total_half_bridges
    }

    /// Plain-English current-sensing description for the Hardware Mapping disclosure.
    pub fn current_sense_summary(&self) -> &'static str {
        if self.is_indexed_stepper {
            "Indexed STEP/DIR driver (internal microstepping current control)"
        } else if self.has_per_phase_shunts {
            "Per-phase current shunts (full FOC torque / current loop)"
        } else {
            "Total-current / voltage mode (no per-phase shunts)"
        }
    }

    /// Clean wiring port label for a channel slice (`hb_start..hb_start+hb_count`) on this stage.
    ///
    /// - Single 4-HB dual H-bridge board: `Port A` (`0..2`), `Port B` (`2..4`), `Port A+B` (`0..3` / `0..4`)
    /// - Multi-stage board with a 4-HB stage `N`: `Port {N+1}A`, `Port {N+1}B`, `Port {N+1}A+B`
    /// - Non-splittable stage (2-HB H-bridge, 3-HB BLDC, indexed stepper): `Port {N+1}`
    pub fn format_port_label(
        &self,
        total_stages: usize,
        hb_start: u8,
        hb_count: u8,
    ) -> String {
        let stage_num = self.stage_idx + 1;
        if self.is_indexed_stepper || self.total_half_bridges < 4 {
            return format!("Port {stage_num}");
        }

        let sub = if hb_count == 2 && hb_start == 0 {
            "A".to_string()
        } else if hb_count == 2 && hb_start == 2 {
            "B".to_string()
        } else if hb_start == 0 && hb_count >= 3 {
            "A+B".to_string()
        } else {
            let end = hb_start.saturating_add(hb_count.saturating_sub(1));
            format!("CH{hb_start}-{end}")
        };

        if total_stages == 1 {
            format!("Port {sub}")
        } else {
            format!("Port {stage_num}{sub}")
        }
    }
}

/// Concrete hardware assignment granted to one logical motor.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MotorHardwareAllocation {
    /// Index of the physical `DriverStageResource` owning this motor.
    pub stage_idx: usize,
    /// Starting half-bridge index on that stage (`0` for indexed STEP/DIR drivers).
    pub hb_start: u8,
    /// Number of half-bridges claimed (`0` for indexed STEP/DIR, `2` DC, `3` BLDC, `4` Stepper).
    pub hb_count: u8,
    /// Clean, human-facing wiring port label (e.g. `"Port A"`, `"Port B"`, `"Port 1"`).
    pub port_label: String,
    /// Logical motor type currently assigned to this allocation.
    pub motor_type: MotorType,
}

impl MotorHardwareAllocation {
    /// Returns the claimed half-bridge span description for the Hardware Mapping disclosure.
    pub fn channel_range_summary(&self) -> String {
        if self.hb_count == 0 {
            "Indexed STEP/DIR (dedicated driver)".to_string()
        } else {
            let end = self.hb_start.saturating_add(self.hb_count.saturating_sub(1));
            format!("Half-Bridges {}..={} ({} HB)", self.hb_start, end, self.hb_count)
        }
    }
}

/// Complete pool of physical motor driver stages on the connected board.
#[derive(Debug, Clone, Default)]
pub struct DriverResourcePool {
    pub stages: Vec<DriverStageResource>,
}

impl DriverResourcePool {
    /// Default single-stage 3-phase BLDC pool (used before any board config is loaded).
    pub fn default_single_bldc() -> Self {
        Self {
            stages: vec![DriverStageResource {
                stage_idx: 0,
                cfg_name: "m0".to_string(),
                driver_ic: "drv8311".to_string(),
                capable_motor_mask: MotorType::Bldc.bit(),
                total_half_bridges: 3,
                is_indexed_stepper: false,
                has_per_phase_shunts: true,
                runtime_configurable: false,
                pwm_frequency_hz: 24_000,
                preferred_motor_type: MotorType::Bldc,
            }],
        }
    }

    /// Constructs a pool directly from explicit stage descriptors (useful for tests
    /// and live firmware register hydration).
    pub fn from_stages(mut stages: Vec<DriverStageResource>) -> Self {
        for (idx, s) in stages.iter_mut().enumerate() {
            s.stage_idx = idx;
        }
        Self { stages }
    }

    /// Hydrates the physical driver stage pool from a parsed `BarefocBoardConfig`.
    ///
    /// Handles BOTH:
    /// - Full multi-half-bridge driver definitions (e.g. a single 4-HB `drv8411a`
    ///   block capable of 2x DC, 1x Stepper, or 1x BLDC), AND
    /// - Split per-channel `h_bridge` blocks (e.g. FishyServo's four 2-pin
    ///   `drv8411a` `topology: h_bridge` blocks, each providing 2 half-bridges = 1 DC).
    pub fn from_board_config(cfg: &BarefocBoardConfig) -> Self {
        let mut stages: Vec<DriverStageResource> = Vec::new();
        let driver_slots = cfg.motor_driver_slots();

        for (drv_name, md) in driver_slots {
            let preset = lookup_driver_preset(&md.driver_type);
            let topo_low = md.topology.trim().to_ascii_lowercase();
            let topo_hint = if topo_low.contains("step") {
                Some(MotorType::Stepper)
            } else if topo_low.contains("dc")
                || topo_low.contains("h_bridge")
                || topo_low.contains("hbridge")
            {
                Some(MotorType::Dc)
            } else if topo_low.contains("bldc")
                || topo_low.contains("3phase")
                || topo_low.contains("foc")
                || topo_low.contains("half_bridge")
            {
                Some(MotorType::Bldc)
            } else {
                None
            };

            let explicit_pin_count = md.pwm_pin.len() + md.high_pwm_pin.len() + md.low_pwm_pin.len();
            let is_split_h_bridge_block = (topo_low == "h_bridge" || topo_low == "hbridge")
                && explicit_pin_count > 0
                && explicit_pin_count <= 2;

            let (mut capable_mask, mut runtime_cfg, mut total_hb, has_shunts, is_indexed, preferred) =
                if let Some(p) = preset {
                    let is_idx = p.half_bridge_count == 0;
                    let chosen = topo_hint
                        .filter(|ty| p.supports(*ty))
                        .unwrap_or_else(|| {
                            if p.supports(MotorType::Bldc) {
                                MotorType::Bldc
                            } else if p.supports(MotorType::Dc) {
                                MotorType::Dc
                            } else if p.supports(MotorType::Stepper) {
                                MotorType::Stepper
                            } else {
                                MotorType::None
                            }
                        });
                    (
                        p.capable_motor_mask,
                        p.runtime_configurable,
                        p.half_bridge_count,
                        p.has_per_phase_shunts,
                        is_idx,
                        chosen,
                    )
                } else {
                    let inferred = topo_hint.unwrap_or(MotorType::Bldc);
                    let hb = fallback_half_bridge_count(
                        &md.topology,
                        md.pwm_pin.len(),
                        md.high_pwm_pin.len() + md.low_pwm_pin.len(),
                    );
                    let is_idx = hb == 0 && inferred == MotorType::Stepper;
                    (inferred.bit(), false, hb, inferred == MotorType::Bldc, is_idx, inferred)
                };

            if is_split_h_bridge_block && total_hb > 2 {
                total_hb = 2;
                capable_mask &= MotorType::Dc.bit();
                runtime_cfg = false;
            }

            let ch_count = md.channel_count().max(1);
            let per_ch_hb = if !is_indexed && ch_count > 1 && total_hb as usize >= ch_count * 2 {
                (total_hb as usize / ch_count) as u8
            } else {
                total_hb
            };

            for ch in 0..ch_count {
                let stage_idx = stages.len();
                let cfg_name = if ch_count == 1 {
                    drv_name.to_string()
                } else {
                    format!("{drv_name}_ch{ch}")
                };
                let stage_preferred = if is_split_h_bridge_block {
                    MotorType::Dc
                } else {
                    preferred
                };
                stages.push(DriverStageResource {
                    stage_idx,
                    cfg_name,
                    driver_ic: md.driver_type.clone(),
                    capable_motor_mask: capable_mask,
                    total_half_bridges: per_ch_hb,
                    is_indexed_stepper: is_indexed,
                    has_per_phase_shunts: has_shunts,
                    runtime_configurable: runtime_cfg,
                    pwm_frequency_hz: if md.pwm_frequency_hz > 0 {
                        md.pwm_frequency_hz
                    } else {
                        24_000
                    },
                    preferred_motor_type: stage_preferred,
                });
            }
        }

        if stages.is_empty() {
            return Self::default_single_bldc();
        }
        Self { stages }
    }

    /// Hydrates a pool from live firmware driver capability registers (`0x250..0x263`)
    /// when a board is connected without a local `.cfg` or when firmware overrides capabilities.
    pub fn from_control_table(table: &[u8]) -> Option<Self> {
        let mut stages = Vec::new();
        for slot in 0..MAX_LOGICAL_MOTORS {
            let mask_off = registers::reg_driver_capable_motor_mask(slot)?;
            let hb_off = registers::reg_driver_half_bridge_count(slot)?;
            if mask_off + 2 > table.len() || hb_off >= table.len() {
                continue;
            }
            let mask = u16::from_le_bytes([table[mask_off], table[mask_off + 1]]);
            if mask == 0 {
                continue;
            }
            let hb = table[hb_off];
            let has_shunts = (mask & MotorType::Bldc.bit()) != 0 && hb == 3;
            let is_indexed = hb == 0 && (mask & MotorType::Stepper.bit()) != 0;
            let runtime_cfg = mask.count_ones() > 1;
            let current_ty = registers::reg_motor_type(slot)
                .and_then(|off| table.get(off).copied())
                .and_then(|raw| MotorType::try_from(raw).ok())
                .filter(|&ty| ty != MotorType::None && (mask & ty.bit()) != 0)
                .unwrap_or_else(|| {
                    if (mask & MotorType::Bldc.bit()) != 0 {
                        MotorType::Bldc
                    } else if (mask & MotorType::Dc.bit()) != 0 {
                        MotorType::Dc
                    } else {
                        MotorType::Stepper
                    }
                });
            stages.push(DriverStageResource {
                stage_idx: stages.len(),
                cfg_name: format!("driver{slot}"),
                driver_ic: "firmware-stage".to_string(),
                capable_motor_mask: mask,
                total_half_bridges: hb,
                is_indexed_stepper: is_indexed,
                has_per_phase_shunts: has_shunts,
                runtime_configurable: runtime_cfg,
                pwm_frequency_hz: 24_000,
                preferred_motor_type: current_ty,
            });
        }
        if stages.is_empty() {
            None
        } else {
            Some(Self { stages })
        }
    }

    /// Returns the stage descriptor for an existing allocation.
    pub fn stage_for(&self, alloc: &MotorHardwareAllocation) -> Option<&DriverStageResource> {
        self.stages.get(alloc.stage_idx)
    }

    /// Ordered list of motor types the board's hardware can support at all
    /// (determines which `+ BLDC` / `+ DC` / `+ Stepper` buttons appear in the rail).
    pub fn supported_motor_types(&self) -> Vec<MotorType> {
        let mut out = Vec::new();
        for ty in [MotorType::Bldc, MotorType::Dc, MotorType::Stepper] {
            if self.stages.iter().any(|s| s.supports(ty)) {
                out.push(ty);
            }
        }
        out
    }

    /// Bitmask of all half-bridges currently occupied on `stage_idx` by `existing`.
    fn occupied_hb_mask(&self, stage_idx: usize, existing: &[MotorHardwareAllocation]) -> u16 {
        let mut mask: u16 = 0;
        for a in existing {
            if a.stage_idx != stage_idx {
                continue;
            }
            if a.hb_count == 0 {
                return u16::MAX;
            }
            for bit in a.hb_start..a.hb_start.saturating_add(a.hb_count) {
                if bit < 16 {
                    mask |= 1u16 << bit;
                }
            }
        }
        mask
    }

    /// Finds the first valid contiguous half-bridge slice on `stage` for `motor_type`.
    /// For 2-HB DC motors on 4-HB stages, prefers aligned H-bridge pairs (`0..2`, `2..4`)
    /// so Port A and Port B stay cleanly aligned.
    fn find_slice_on_stage(
        &self,
        stage: &DriverStageResource,
        motor_type: MotorType,
        existing: &[MotorHardwareAllocation],
    ) -> Option<(u8, u8)> {
        if !stage.supports(motor_type) {
            return None;
        }
        let occ = self.occupied_hb_mask(stage.stage_idx, existing);
        if stage.is_indexed_stepper {
            return if occ == 0 { Some((0, 0)) } else { None };
        }

        let need = motor_type.half_bridge_claim();
        if need == 0 || need > stage.total_half_bridges {
            return None;
        }

        let align_step = if motor_type == MotorType::Dc && stage.total_half_bridges >= 4 {
            2u8
        } else {
            1u8
        };

        let mut start = 0u8;
        while start + need <= stage.total_half_bridges {
            let mut slice_mask = 0u16;
            for b in start..start + need {
                slice_mask |= 1u16 << b;
            }
            if (occ & slice_mask) == 0 {
                return Some((start, need));
            }
            start = start.saturating_add(align_step);
        }

        if align_step > 1 {
            for s in 0..=stage.total_half_bridges.saturating_sub(need) {
                let mut slice_mask = 0u16;
                for b in s..s + need {
                    slice_mask |= 1u16 << b;
                }
                if (occ & slice_mask) == 0 {
                    return Some((s, need));
                }
            }
        }
        None
    }

    /// Ranks candidate stages for `motor_type` so adding one motor preserves the best
    /// remaining hardware for other motor types (lower score = better fit).
    fn stage_fit_score(
        &self,
        stage: &DriverStageResource,
        motor_type: MotorType,
        existing: &[MotorHardwareAllocation],
    ) -> (u8, u8, u8, usize) {
        let occ = self.occupied_hb_mask(stage.stage_idx, existing);
        let free_hb = if stage.is_indexed_stepper {
            0
        } else {
            stage
                .total_half_bridges
                .saturating_sub(occ.count_ones() as u8)
        };
        let need = motor_type.half_bridge_claim();
        let leftover = free_hb.saturating_sub(need);

        match motor_type {
            MotorType::Stepper => {
                let tier = if stage.is_indexed_stepper { 0 } else { 1 };
                let shunt_penalty = u8::from(stage.has_per_phase_shunts);
                (tier, shunt_penalty, leftover, stage.stage_idx)
            }
            MotorType::Bldc => {
                let tier = if stage.has_per_phase_shunts { 0 } else { 1 };
                (tier, leftover, 0, stage.stage_idx)
            }
            MotorType::Dc => {
                let tier = if !stage.has_per_phase_shunts && (stage.total_half_bridges == 2 || occ != 0) {
                    0
                } else if !stage.has_per_phase_shunts {
                    1
                } else {
                    2
                };
                let bldc_capable_penalty = u8::from(stage.supports(MotorType::Bldc));
                (tier, bldc_capable_penalty, leftover, stage.stage_idx)
            }
            MotorType::None => (255, 255, 255, stage.stage_idx),
        }
    }

    /// Allocates the best available physical stage & half-bridge slice for `motor_type`
    /// without moving any `existing` motor allocations.
    pub fn allocate_best_fit(
        &self,
        motor_type: MotorType,
        existing: &[MotorHardwareAllocation],
    ) -> Option<MotorHardwareAllocation> {
        if motor_type == MotorType::None || existing.len() >= MAX_LOGICAL_MOTORS {
            return None;
        }

        let mut best: Option<((u8, u8, u8, usize), MotorHardwareAllocation)> = None;
        let total_stages = self.stages.len();

        for stage in &self.stages {
            if let Some((hb_start, hb_count)) = self.find_slice_on_stage(stage, motor_type, existing) {
                let score = self.stage_fit_score(stage, motor_type, existing);
                let port_label = stage.format_port_label(total_stages, hb_start, hb_count);
                let candidate = MotorHardwareAllocation {
                    stage_idx: stage.stage_idx,
                    hb_start,
                    hb_count,
                    port_label,
                    motor_type,
                };
                let replace = match &best {
                    None => true,
                    Some((best_score, _)) => score < *best_score,
                };
                if replace {
                    best = Some((score, candidate));
                }
            }
        }
        best.map(|(_, alloc)| alloc)
    }

    /// Returns `true` if another logical motor of `motor_type` can be added right now.
    pub fn can_allocate(
        &self,
        motor_type: MotorType,
        existing: &[MotorHardwareAllocation],
    ) -> bool {
        self.allocate_best_fit(motor_type, existing).is_some()
    }

    /// Attempts to change the motor type of an existing motor at `target_idx` in `existing`.
    pub fn reallocate_motor(
        &self,
        target_idx: usize,
        new_type: MotorType,
        existing: &[MotorHardwareAllocation],
    ) -> Option<MotorHardwareAllocation> {
        if new_type == MotorType::None || target_idx >= existing.len() {
            return None;
        }
        let current = &existing[target_idx];
        let others: Vec<MotorHardwareAllocation> = existing
            .iter()
            .enumerate()
            .filter(|(i, _)| *i != target_idx)
            .map(|(_, a)| a.clone())
            .collect();

        if let Some(stage) = self.stages.get(current.stage_idx) {
            if let Some((hb_start, hb_count)) = self.find_slice_on_stage(stage, new_type, &others) {
                return Some(MotorHardwareAllocation {
                    stage_idx: stage.stage_idx,
                    hb_start,
                    hb_count,
                    port_label: stage.format_port_label(self.stages.len(), hb_start, hb_count),
                    motor_type: new_type,
                });
            }
        }

        self.allocate_best_fit(new_type, &others)
    }

    /// Returns `true` if the motor at `target_idx` can switch to `new_type` without
    /// violating the board's remaining hardware capacity.
    pub fn can_change_type(
        &self,
        target_idx: usize,
        new_type: MotorType,
        existing: &[MotorHardwareAllocation],
    ) -> bool {
        self.reallocate_motor(target_idx, new_type, existing).is_some()
    }

    /// Computes how many additional motors of `motor_type` could still be added
    /// simultaneously (capped by `MAX_LOGICAL_MOTORS`).
    pub fn max_additional_of_type(
        &self,
        motor_type: MotorType,
        existing: &[MotorHardwareAllocation],
    ) -> usize {
        let mut sim = existing.to_vec();
        let mut count = 0;
        while let Some(a) = self.allocate_best_fit(motor_type, &sim) {
            sim.push(a);
            count += 1;
        }
        count
    }

    /// Plain-English tooltip explaining why a `+ BLDC` / `+ DC` / `+ Stepper` button is disabled.
    pub fn allocation_block_reason(
        &self,
        motor_type: MotorType,
        existing: &[MotorHardwareAllocation],
    ) -> Option<String> {
        if self.can_allocate(motor_type, existing) {
            return None;
        }
        let name = motor_type_short_name(motor_type);
        if existing.len() >= MAX_LOGICAL_MOTORS {
            return Some(format!(
                "Maximum of {MAX_LOGICAL_MOTORS} logical motors reached. Remove a motor to add another."
            ));
        }
        if !self.stages.iter().any(|s| s.supports(motor_type)) {
            return Some(format!(
                "This board has no motor port capable of driving a {name} motor."
            ));
        }
        let need_desc = match motor_type {
            MotorType::Bldc => "a 3-phase motor output",
            MotorType::Dc => "an H-bridge motor output",
            MotorType::Stepper => "a dual H-bridge or stepper output",
            MotorType::None => "an output",
        };
        Some(format!(
            "No free port available for another {name} motor (requires {need_desc}). Remove an existing motor to free capacity."
        ))
    }

    /// Concise, human-friendly remaining capacity summary for the motor rail.
    pub fn remaining_capacity_summary(&self, existing: &[MotorHardwareAllocation]) -> String {
        if existing.len() >= MAX_LOGICAL_MOTORS {
            return format!("All {MAX_LOGICAL_MOTORS} motor slots in use");
        }
        let free_bldc = self.max_additional_of_type(MotorType::Bldc, existing);
        let free_dc = self.max_additional_of_type(MotorType::Dc, existing);
        let free_stepper = self.max_additional_of_type(MotorType::Stepper, existing);

        if free_bldc == 0 && free_dc == 0 && free_stepper == 0 {
            return "All outputs in use".to_string();
        }

        let mut parts: Vec<String> = Vec::new();
        if free_bldc > 0 {
            parts.push(format!("{free_bldc} BLDC"));
        }
        if free_dc > 0 {
            parts.push(format!("{free_dc} DC"));
        }
        if free_stepper > 0 {
            parts.push(format!("{free_stepper} Stepper"));
        }

        if parts.len() == 1 {
            format!(
                "{} output{} free",
                parts[0],
                if free_bldc == 1 || free_dc == 1 || free_stepper == 1 {
                    ""
                } else {
                    "s"
                }
            )
        } else {
            format!("Room for {}", parts.join(" or "))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn drv8411_stage() -> DriverStageResource {
        DriverStageResource {
            stage_idx: 0,
            cfg_name: "drv0".to_string(),
            driver_ic: "drv8411a".to_string(),
            capable_motor_mask: MotorType::Dc.bit() | MotorType::Stepper.bit() | MotorType::Bldc.bit(),
            total_half_bridges: 4,
            is_indexed_stepper: false,
            has_per_phase_shunts: false,
            runtime_configurable: true,
            pwm_frequency_hz: 24_000,
            preferred_motor_type: MotorType::Dc,
        }
    }

    fn drv8311_stage(stage_idx: usize) -> DriverStageResource {
        DriverStageResource {
            stage_idx,
            cfg_name: format!("bldc{stage_idx}"),
            driver_ic: "drv8311".to_string(),
            capable_motor_mask: MotorType::Bldc.bit(),
            total_half_bridges: 3,
            is_indexed_stepper: false,
            has_per_phase_shunts: true,
            runtime_configurable: false,
            pwm_frequency_hz: 24_000,
            preferred_motor_type: MotorType::Bldc,
        }
    }

    fn tmc2209_stage(stage_idx: usize) -> DriverStageResource {
        DriverStageResource {
            stage_idx,
            cfg_name: format!("step{stage_idx}"),
            driver_ic: "tmc2209".to_string(),
            capable_motor_mask: MotorType::Stepper.bit(),
            total_half_bridges: 0,
            is_indexed_stepper: true,
            has_per_phase_shunts: false,
            runtime_configurable: false,
            pwm_frequency_hz: 24_000,
            preferred_motor_type: MotorType::Stepper,
        }
    }

    #[test]
    fn single_drv8411_allows_two_dc_or_one_stepper_or_one_bldc() {
        let pool = DriverResourcePool::from_stages(vec![drv8411_stage()]);
        assert_eq!(
            pool.supported_motor_types(),
            vec![MotorType::Bldc, MotorType::Dc, MotorType::Stepper]
        );

        let a1 = pool.allocate_best_fit(MotorType::Dc, &[]).unwrap();
        assert_eq!(a1.port_label, "Port A");
        assert_eq!((a1.hb_start, a1.hb_count), (0, 2));

        assert!(pool.can_allocate(MotorType::Dc, &[a1.clone()]));
        assert!(!pool.can_allocate(MotorType::Bldc, &[a1.clone()]));
        assert!(!pool.can_allocate(MotorType::Stepper, &[a1.clone()]));

        let a2 = pool.allocate_best_fit(MotorType::Dc, &[a1.clone()]).unwrap();
        assert_eq!(a2.port_label, "Port B");
        assert_eq!((a2.hb_start, a2.hb_count), (2, 2));

        let both_dc = vec![a1, a2];
        assert!(!pool.can_allocate(MotorType::Dc, &both_dc));
        assert!(!pool.can_allocate(MotorType::Bldc, &both_dc));
        assert!(!pool.can_allocate(MotorType::Stepper, &both_dc));
        assert_eq!(pool.remaining_capacity_summary(&both_dc), "All outputs in use");

        let stp = pool.allocate_best_fit(MotorType::Stepper, &[]).unwrap();
        assert_eq!(stp.port_label, "Port A+B");
        assert_eq!((stp.hb_start, stp.hb_count), (0, 4));
        assert!(!pool.can_allocate(MotorType::Dc, &[stp.clone()]));
        assert!(!pool.can_allocate(MotorType::Stepper, &[stp]));

        let bldc = pool.allocate_best_fit(MotorType::Bldc, &[]).unwrap();
        assert_eq!(bldc.port_label, "Port A+B");
        assert_eq!((bldc.hb_start, bldc.hb_count), (0, 3));
        assert!(!pool.can_allocate(MotorType::Bldc, &[bldc.clone()]));
        assert!(!pool.can_allocate(MotorType::Dc, &[bldc]));
    }

    #[test]
    fn hybrid_drv8411_and_drv8311_best_fit_preserves_bldc_stage() {
        let pool = DriverResourcePool::from_stages(vec![drv8411_stage(), drv8311_stage(1)]);

        let bldc = pool.allocate_best_fit(MotorType::Bldc, &[]).unwrap();
        assert_eq!(bldc.stage_idx, 1);
        assert_eq!(bldc.port_label, "Port 2");

        let dc1 = pool.allocate_best_fit(MotorType::Dc, &[bldc.clone()]).unwrap();
        assert_eq!(dc1.stage_idx, 0);
        assert_eq!(dc1.port_label, "Port 1A");

        let dc2 = pool
            .allocate_best_fit(MotorType::Dc, &[bldc.clone(), dc1.clone()])
            .unwrap();
        assert_eq!(dc2.stage_idx, 0);
        assert_eq!(dc2.port_label, "Port 1B");

        let all = vec![bldc, dc1, dc2];
        assert!(!pool.can_allocate(MotorType::Bldc, &all));
        assert!(!pool.can_allocate(MotorType::Dc, &all));
        assert!(!pool.can_allocate(MotorType::Stepper, &all));
    }

    #[test]
    fn removing_motor_keeps_other_ports_pinned_and_frees_removed_port() {
        let pool = DriverResourcePool::from_stages(vec![drv8411_stage()]);
        let a1 = pool.allocate_best_fit(MotorType::Dc, &[]).unwrap();
        let a2 = pool.allocate_best_fit(MotorType::Dc, &[a1.clone()]).unwrap();
        assert_eq!(a1.port_label, "Port A");
        assert_eq!(a2.port_label, "Port B");

        let remaining = vec![a2.clone()];
        assert_eq!(remaining[0].port_label, "Port B");

        let a3 = pool.allocate_best_fit(MotorType::Dc, &remaining).unwrap();
        assert_eq!(a3.port_label, "Port A");
    }

    #[test]
    fn in_place_type_switch_respects_shared_stage_capacity() {
        let pool = DriverResourcePool::from_stages(vec![drv8411_stage()]);
        let a1 = pool.allocate_best_fit(MotorType::Dc, &[]).unwrap();
        assert!(pool.can_change_type(0, MotorType::Stepper, &[a1.clone()]));
        assert!(pool.can_change_type(0, MotorType::Bldc, &[a1.clone()]));

        let a2 = pool.allocate_best_fit(MotorType::Dc, &[a1.clone()]).unwrap();
        let pair = vec![a1, a2];
        assert!(!pool.can_change_type(0, MotorType::Stepper, &pair));
        assert!(!pool.can_change_type(0, MotorType::Bldc, &pair));
        assert!(pool.can_change_type(0, MotorType::Dc, &pair));
    }

    #[test]
    fn tmc2209_stepper_does_not_consume_bldc_half_bridges() {
        let pool = DriverResourcePool::from_stages(vec![drv8311_stage(0), tmc2209_stage(1)]);
        let stp = pool.allocate_best_fit(MotorType::Stepper, &[]).unwrap();
        assert_eq!(stp.stage_idx, 1);
        assert_eq!(stp.hb_count, 0);
        assert_eq!(stp.port_label, "Port 2");

        let bldc = pool.allocate_best_fit(MotorType::Bldc, &[stp.clone()]).unwrap();
        assert_eq!(bldc.stage_idx, 0);
        assert_eq!(bldc.hb_count, 3);
        assert_eq!(bldc.port_label, "Port 1");
    }

    #[test]
    fn split_fishyservo_blocks_allow_four_dc_and_block_bldc_stepper() {
        let raw_cfg = r#"
[board]
name: fishyservo-test
mcu: STM32H503CBT6
family: stm32h5

[safety]
max_voltage: 6.0

[communication sensor_bus]
protocol: i2c
role: master
peripheral: I2C1
sda: PB7
scl: PB6

[sensor s0]
type: as5600
bus: sensor_bus
address: 0x36

[motor_driver m0]
type: drv8411a
topology: h_bridge
high_pwm_pin: PA9
low_pwm_pin: PB0

[motor_driver m1]
type: drv8411a
topology: h_bridge
high_pwm_pin: PA8
low_pwm_pin: PB15

[motor_driver m2]
type: drv8411a
topology: h_bridge
high_pwm_pin: PA6
low_pwm_pin: PA7

[motor_driver m3]
type: drv8411a
topology: h_bridge
high_pwm_pin: PA15
low_pwm_pin: PB5
"#;
        let cfg = bare_bsp::parse_barefoc_cfg(raw_cfg).expect("parse fishyservo test cfg");
        let pool = DriverResourcePool::from_board_config(&cfg);
        assert_eq!(pool.stages.len(), 4);
        assert_eq!(pool.supported_motor_types(), vec![MotorType::Dc]);

        let mut allocs = Vec::new();
        for expected_port in ["Port 1", "Port 2", "Port 3", "Port 4"] {
            let a = pool.allocate_best_fit(MotorType::Dc, &allocs).unwrap();
            assert_eq!(a.port_label, expected_port);
            allocs.push(a);
        }
        assert!(!pool.can_allocate(MotorType::Dc, &allocs));
        assert!(!pool.can_allocate(MotorType::Bldc, &[]));
        assert!(!pool.can_allocate(MotorType::Stepper, &[]));
    }
}
