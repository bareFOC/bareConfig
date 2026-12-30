//! Logical Motor Bank (`DriverResourcePool`) and Sensor Port state service.

use serde::{Deserialize, Serialize};

use crate::bsp::driver_pool::{
    motor_type_short_name, DriverResourcePool, MotorHardwareAllocation, MAX_LOGICAL_MOTORS,
};
use crate::bsp::schema::BarefocBoardConfig;
use crate::engine::registers::{self, MotorType};
use crate::engine::worker::{DiscoveredSensorInfo, WorkerCommand};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LogicalMotorView {
    pub slot: usize,
    pub name: String,
    pub motor_type: String,
    pub wiring_port: String,
    pub driver_stage_name: String,
    pub half_bridges_used: u8,
    pub enabled: bool,
    pub pole_pairs: u16,
    pub phase_resistance_ohm: f32,
    pub phase_inductance_h: f32,
    pub kv_rating: f32,
    pub voltage_align_v: f32,
    pub pwm_frequency_hz: u32,
    pub zero_electric_angle_rad: f32,
    pub sensor_direction: i8,
    pub aligned: bool,
    pub sensor_slot: Option<usize>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct MotorUpdatePatch {
    pub name: Option<String>,
    pub motor_type: Option<String>,
    pub enabled: Option<bool>,
    pub pole_pairs: Option<u16>,
    pub phase_resistance_ohm: Option<f32>,
    pub phase_inductance_h: Option<f32>,
    pub kv_rating: Option<f32>,
    pub voltage_align_v: Option<f32>,
    pub pwm_frequency_hz: Option<u32>,
    pub sensor_slot: Option<Option<usize>>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SensorPortView {
    pub slot: usize,
    pub name: String,
    pub sensor_type: String,
    pub bus: String,
    pub bus_addr_or_cs: u8,
    pub runtime_configurable: bool,
    pub supported_mask: u16,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SensorBusConfig {
    pub bus_freq_hz: u32,
    pub range: u8,
    pub averaging: u8,
    pub crc_enable: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MotorBankSnapshot {
    pub motors: Vec<LogicalMotorView>,
    pub remaining_capacity: String,
    pub can_add_bldc: bool,
    pub can_add_dc: bool,
    pub can_add_stepper: bool,
    pub sensors: Vec<SensorPortView>,
    pub discovered_sensors: Vec<DiscoveredSensorInfo>,
    pub sensor_bus: SensorBusConfig,
}

pub fn parse_motor_type(raw: &str) -> Result<MotorType, String> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "bldc" | "pmsm" | "3phase" => Ok(MotorType::Bldc),
        "dc" | "brushed" | "brushed_dc" => Ok(MotorType::Dc),
        "stepper" | "step" => Ok(MotorType::Stepper),
        other => Err(format!(
            "Unknown motor_type '{other}'. Expected 'bldc', 'dc', or 'stepper'"
        )),
    }
}

fn motor_bank_base(slot: usize) -> Option<usize> {
    if slot < MAX_LOGICAL_MOTORS {
        Some(0x60 + slot * 0x20)
    } else {
        None
    }
}

#[derive(Debug, Clone)]
pub struct MotorService {
    pub pool: DriverResourcePool,
    pub allocations: Vec<MotorHardwareAllocation>,
    pub motors: Vec<LogicalMotorView>,
    pub sensors: Vec<SensorPortView>,
    pub discovered_sensors: Vec<DiscoveredSensorInfo>,
    pub sensor_bus: SensorBusConfig,
}

impl Default for MotorService {
    fn default() -> Self {
        Self {
            pool: DriverResourcePool::default_single_bldc(),
            allocations: Vec::new(),
            motors: Vec::new(),
            sensors: Vec::new(),
            discovered_sensors: Vec::new(),
            sensor_bus: SensorBusConfig {
                bus_freq_hz: 1_000_000,
                range: 0,
                averaging: 1,
                crc_enable: true,
            },
        }
    }
}

impl MotorService {
    pub fn sync_from_board_config(&mut self, cfg: &BarefocBoardConfig) {
        self.pool = DriverResourcePool::from_board_config(cfg);
        self.sensors.clear();
        for (slot, (name, s)) in cfg.sensor.iter().enumerate().take(MAX_LOGICAL_MOTORS) {
            let sensor_type = s
                .sensor_type
                .clone()
                .unwrap_or_else(|| "auto".to_string());
            let runtime_configurable =
                sensor_type.eq_ignore_ascii_case("auto") || sensor_type.eq_ignore_ascii_case("none");
            self.sensors.push(SensorPortView {
                slot,
                name: name.clone(),
                sensor_type,
                bus: s.bus.clone().unwrap_or_else(|| "onboard".to_string()),
                bus_addr_or_cs: slot as u8,
                runtime_configurable,
                supported_mask: 0x7FFF,
            });
        }

        self.allocations.clear();
        self.motors.clear();
        let stages = self.pool.stages.clone();
        for stage in &stages {
            if self.motors.len() >= MAX_LOGICAL_MOTORS {
                break;
            }
            if let Some(alloc) = self
                .pool
                .allocate_best_fit(stage.preferred_motor_type, &self.allocations)
            {
                let slot = self.motors.len();
                let st_ref = self.pool.stage_for(&alloc).unwrap_or(stage);
                let sensor_slot = if slot < self.sensors.len() {
                    Some(slot)
                } else {
                    None
                };
                self.motors.push(LogicalMotorView {
                    slot,
                    name: format!("Motor M{slot}"),
                    motor_type: motor_type_short_name(alloc.motor_type).to_string(),
                    wiring_port: alloc.port_label.clone(),
                    driver_stage_name: st_ref.driver_ic.clone(),
                    half_bridges_used: alloc.hb_count,
                    enabled: true,
                    pole_pairs: cfg.defaults.pole_pairs as u16,
                    phase_resistance_ohm: 0.5,
                    phase_inductance_h: 0.0002,
                    kv_rating: 100.0,
                    voltage_align_v: (cfg.defaults.voltage_limit * 0.25).clamp(1.0, 4.0),
                    pwm_frequency_hz: st_ref.pwm_frequency_hz,
                    zero_electric_angle_rad: 0.0,
                    sensor_direction: 1,
                    aligned: false,
                    sensor_slot,
                });
                self.allocations.push(alloc);
            }
        }
    }

    fn motor_pos(&self, slot: usize) -> Option<usize> {
        self.motors.iter().position(|m| m.slot == slot)
    }

    fn next_free_slot(&self) -> Option<usize> {
        (0..MAX_LOGICAL_MOTORS).find(|cand| !self.motors.iter().any(|m| m.slot == *cand))
    }

    pub fn sync_from_control_table(&mut self, table: &[u8]) {
        if table.len() >= 0x5B {
            let freq = u32::from_le_bytes([table[0x54], table[0x55], table[0x56], table[0x57]]);
            if freq > 0 {
                self.sensor_bus.bus_freq_hz = freq;
            }
            self.sensor_bus.range = table[0x58];
            self.sensor_bus.averaging = table[0x59];
            self.sensor_bus.crc_enable = table[0x5A] != 0;
        }
        for m in self.motors.iter_mut() {
            let Some(base) = motor_bank_base(m.slot) else {
                continue;
            };
            if base + 0x18 <= table.len() {
                let pp = u16::from_le_bytes([table[base], table[base + 1]]);
                if pp > 0 {
                    m.pole_pairs = pp;
                }
                let r = f32::from_le_bytes([
                    table[base + 2],
                    table[base + 3],
                    table[base + 4],
                    table[base + 5],
                ]);
                if r.is_finite() && r > 0.0 {
                    m.phase_resistance_ohm = r;
                }
                let l = f32::from_le_bytes([
                    table[base + 6],
                    table[base + 7],
                    table[base + 8],
                    table[base + 9],
                ]);
                if l.is_finite() && l >= 0.0 {
                    m.phase_inductance_h = l;
                }
                let kv = f32::from_le_bytes([
                    table[base + 10],
                    table[base + 11],
                    table[base + 12],
                    table[base + 13],
                ]);
                if kv.is_finite() && kv > 0.0 {
                    m.kv_rating = kv;
                }
                let za = f32::from_le_bytes([
                    table[base + 14],
                    table[base + 15],
                    table[base + 16],
                    table[base + 17],
                ]);
                if za.is_finite() {
                    m.zero_electric_angle_rad = za;
                }
                let dir = table[base + 18] as i8;
                if dir == 1 || dir == -1 {
                    m.sensor_direction = dir;
                }
                let va = f32::from_le_bytes([
                    table[base + 20],
                    table[base + 21],
                    table[base + 22],
                    table[base + 23],
                ]);
                if va.is_finite() && va > 0.0 {
                    m.voltage_align_v = va;
                }
            }
        }
    }

    pub fn snapshot(&self) -> MotorBankSnapshot {
        let can_add = self.motors.len() < MAX_LOGICAL_MOTORS;
        MotorBankSnapshot {
            motors: self.motors.clone(),
            remaining_capacity: self.pool.remaining_capacity_summary(&self.allocations),
            can_add_bldc: can_add && self.pool.can_allocate(MotorType::Bldc, &self.allocations),
            can_add_dc: can_add && self.pool.can_allocate(MotorType::Dc, &self.allocations),
            can_add_stepper: can_add
                && self.pool.can_allocate(MotorType::Stepper, &self.allocations),
            sensors: self.sensors.clone(),
            discovered_sensors: self.discovered_sensors.clone(),
            sensor_bus: self.sensor_bus.clone(),
        }
    }

    pub fn add_motor(
        &mut self,
        node_id: u8,
        motor_type: MotorType,
        name: Option<String>,
    ) -> Result<(LogicalMotorView, Vec<WorkerCommand>), String> {
        let Some(slot) = self.next_free_slot() else {
            return Err(format!(
                "Maximum logical motor slots ({MAX_LOGICAL_MOTORS}) reached"
            ));
        };
        let alloc = self
            .pool
            .allocate_best_fit(motor_type, &self.allocations)
            .ok_or_else(|| {
                self.pool
                    .allocation_block_reason(motor_type, &self.allocations)
                    .unwrap_or_else(|| "No free motor port available".to_string())
            })?;

        let driver_stage_name = self
            .pool
            .stage_for(&alloc)
            .map(|s| s.driver_ic.clone())
            .unwrap_or_else(|| "driver".to_string());
        let pwm_hz = self
            .pool
            .stage_for(&alloc)
            .map(|s| s.pwm_frequency_hz)
            .unwrap_or(24_000);
        let motor = LogicalMotorView {
            slot,
            name: name.unwrap_or_else(|| format!("Motor M{slot}")),
            motor_type: motor_type_short_name(motor_type).to_string(),
            wiring_port: alloc.port_label.clone(),
            driver_stage_name,
            half_bridges_used: alloc.hb_count,
            enabled: true,
            pole_pairs: if motor_type == MotorType::Bldc { 7 } else { 1 },
            phase_resistance_ohm: 0.5,
            phase_inductance_h: 0.0002,
            kv_rating: 100.0,
            voltage_align_v: 3.0,
            pwm_frequency_hz: pwm_hz,
            zero_electric_angle_rad: 0.0,
            sensor_direction: 1,
            aligned: false,
            sensor_slot: if slot < self.sensors.len() {
                Some(slot)
            } else {
                None
            },
        };
        let insert_pos = self.motors.partition_point(|m| m.slot < slot);
        self.allocations.insert(insert_pos, alloc);
        self.motors.insert(insert_pos, motor.clone());

        let mut cmds = Vec::new();
        if let Some(addr) = registers::reg_motor_type(slot) {
            cmds.push(WorkerCommand::WriteRegister {
                node_id,
                address: addr as u16,
                data: vec![motor_type as u8],
            });
        }
        let max_slot_count = self.motors.iter().map(|m| m.slot + 1).max().unwrap_or(1);
        cmds.push(WorkerCommand::ConfigureSimBoard {
            motor_count: max_slot_count,
            sensor_count: self.sensors.len().max(max_slot_count),
        });
        Ok((motor, cmds))
    }

    pub fn remove_motor(
        &mut self,
        node_id: u8,
        slot: usize,
    ) -> Result<Vec<WorkerCommand>, String> {
        let Some(pos) = self.motor_pos(slot) else {
            return Err(format!("Motor slot M{slot} does not exist"));
        };
        self.motors.remove(pos);
        self.allocations.remove(pos);
        let mut cmds = Vec::new();
        if let Some(addr) = registers::reg_motor_type(slot) {
            cmds.push(WorkerCommand::WriteRegister {
                node_id,
                address: addr as u16,
                data: vec![MotorType::None as u8],
            });
        }
        let max_slot_count = self.motors.iter().map(|m| m.slot + 1).max().unwrap_or(1);
        cmds.push(WorkerCommand::ConfigureSimBoard {
            motor_count: max_slot_count,
            sensor_count: self.sensors.len().max(1),
        });
        Ok(cmds)
    }

    pub fn update_motor(
        &mut self,
        node_id: u8,
        slot: usize,
        patch: MotorUpdatePatch,
    ) -> Result<(LogicalMotorView, Vec<WorkerCommand>), String> {
        let Some(pos) = self.motor_pos(slot) else {
            return Err(format!("Motor slot M{slot} does not exist"));
        };
        let mut cmds = Vec::new();

        if let Some(ty_str) = &patch.motor_type {
            let new_ty = parse_motor_type(ty_str)?;
            let new_alloc = self
                .pool
                .reallocate_motor(pos, new_ty, &self.allocations)
                .ok_or_else(|| {
                    self.pool
                        .allocation_block_reason(new_ty, &self.allocations)
                        .unwrap_or_else(|| "Cannot switch motor type on current board".to_string())
                })?;
            let chip = self
                .pool
                .stage_for(&new_alloc)
                .map(|s| s.driver_ic.clone())
                .unwrap_or_else(|| "driver".to_string());
            self.motors[pos].motor_type = motor_type_short_name(new_ty).to_string();
            self.motors[pos].wiring_port = new_alloc.port_label.clone();
            self.motors[pos].driver_stage_name = chip;
            self.motors[pos].half_bridges_used = new_alloc.hb_count;
            self.allocations[pos] = new_alloc;
            if let Some(addr) = registers::reg_motor_type(slot) {
                cmds.push(WorkerCommand::WriteRegister {
                    node_id,
                    address: addr as u16,
                    data: vec![new_ty as u8],
                });
            }
        }

        let mut push_slot_cfg = false;
        let m = &mut self.motors[pos];
        if let Some(name) = patch.name {
            m.name = name;
        }
        if let Some(enabled) = patch.enabled {
            m.enabled = enabled;
            cmds.push(WorkerCommand::SetMotorEnabled {
                node_id,
                motor_slot: slot,
                enabled,
            });
        }
        if let Some(pp) = patch.pole_pairs {
            if pp == 0 || pp > 100 {
                return Err("pole_pairs must be in 1..=100".to_string());
            }
            m.pole_pairs = pp;
            push_slot_cfg = true;
        }
        if let Some(r) = patch.phase_resistance_ohm {
            if !r.is_finite() || r <= 0.0 {
                return Err("phase_resistance_ohm must be positive".to_string());
            }
            m.phase_resistance_ohm = r;
            push_slot_cfg = true;
        }
        if let Some(l) = patch.phase_inductance_h {
            if !l.is_finite() || l < 0.0 {
                return Err("phase_inductance_h must be non-negative".to_string());
            }
            m.phase_inductance_h = l;
            push_slot_cfg = true;
        }
        if let Some(kv) = patch.kv_rating {
            if !kv.is_finite() || kv <= 0.0 {
                return Err("kv_rating must be positive".to_string());
            }
            m.kv_rating = kv;
            push_slot_cfg = true;
        }
        if let Some(va) = patch.voltage_align_v {
            if !va.is_finite() || va <= 0.0 {
                return Err("voltage_align_v must be positive".to_string());
            }
            m.voltage_align_v = va;
            push_slot_cfg = true;
        }
        if let Some(pwm) = patch.pwm_frequency_hz {
            if !(5_000..=100_000).contains(&pwm) {
                return Err("pwm_frequency_hz must be in 5_000..=100_000 Hz".to_string());
            }
            m.pwm_frequency_hz = pwm;
            push_slot_cfg = true;
        }
        if let Some(ss) = patch.sensor_slot {
            m.sensor_slot = ss;
        }

        if push_slot_cfg {
            cmds.push(WorkerCommand::WriteMotorSlotConfig {
                node_id,
                motor_slot: slot,
                pole_pairs: m.pole_pairs,
                phase_resistance: m.phase_resistance_ohm,
                phase_inductance: m.phase_inductance_h,
                kv_rating: m.kv_rating,
                voltage_align: m.voltage_align_v,
                pwm_frequency_hz: m.pwm_frequency_hz,
            });
        }

        Ok((m.clone(), cmds))
    }

    pub fn set_enabled(
        &mut self,
        node_id: u8,
        slot: usize,
        enabled: bool,
    ) -> Result<Vec<WorkerCommand>, String> {
        let Some(pos) = self.motor_pos(slot) else {
            return Err(format!("Motor slot M{slot} does not exist"));
        };
        self.motors[pos].enabled = enabled;
        Ok(vec![WorkerCommand::SetMotorEnabled {
            node_id,
            motor_slot: slot,
            enabled,
        }])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bsp::samples::DEFAULT_MINIATA_SAMPLE;
    use crate::bsp::schema::parse_barefoc_cfg;

    #[test]
    fn enforces_driver_capacity_on_add_and_remove() {
        let cfg = parse_barefoc_cfg(DEFAULT_MINIATA_SAMPLE).unwrap();
        let mut svc = MotorService::default();
        svc.sync_from_board_config(&cfg);
        assert!(!svc.motors.is_empty());
        let initial_len = svc.motors.len();
        svc.remove_motor(1, 0).unwrap();
        assert_eq!(svc.motors.len(), initial_len - 1);
        let (m, _) = svc
            .add_motor(1, MotorType::Bldc, Some("Primary".to_string()))
            .unwrap();
        assert_eq!(m.name, "Primary");
        assert_eq!(m.slot, 0);
    }

    #[test]
    fn remove_preserves_physical_slots_and_add_reuses_lowest_free_slot() {
        let mut svc = MotorService::default();
        svc.motors = (0..3)
            .map(|slot| LogicalMotorView {
                slot,
                name: format!("Motor M{slot}"),
                motor_type: "BLDC".to_string(),
                wiring_port: format!("U{slot}/V{slot}/W{slot}"),
                driver_stage_name: "DRV8311".to_string(),
                half_bridges_used: 3,
                enabled: true,
                pole_pairs: 7,
                phase_resistance_ohm: 0.5,
                phase_inductance_h: 0.0002,
                kv_rating: 100.0,
                voltage_align_v: 3.0,
                pwm_frequency_hz: 24_000,
                zero_electric_angle_rad: 0.0,
                sensor_direction: 1,
                aligned: false,
                sensor_slot: Some(slot),
            })
            .collect();
        svc.allocations = (0..3)
            .map(|i| MotorHardwareAllocation {
                stage_idx: i,
                hb_start: 0,
                hb_count: 3,
                port_label: format!("U{i}/V{i}/W{i}"),
                motor_type: MotorType::Bldc,
            })
            .collect();
        svc.pool = DriverResourcePool {
            stages: (0..3)
                .map(|i| crate::bsp::driver_pool::DriverStageResource {
                    stage_idx: i,
                    cfg_name: format!("m{i}"),
                    driver_ic: "DRV8311".to_string(),
                    capable_motor_mask: 0x02,
                    total_half_bridges: 3,
                    is_indexed_stepper: false,
                    has_per_phase_shunts: false,
                    runtime_configurable: false,
                    pwm_frequency_hz: 24_000,
                    preferred_motor_type: MotorType::Bldc,
                })
                .collect(),
        };

        // Remove physical M0: M1 and M2 must keep physical slots 1 and 2.
        let cmds = svc.remove_motor(0x26, 0).unwrap();
        let slots: Vec<usize> = svc.motors.iter().map(|m| m.slot).collect();
        assert_eq!(slots, vec![1, 2]);
        assert!(cmds.iter().any(|c| matches!(
            c,
            WorkerCommand::WriteRegister {
                address,
                data,
                ..
            } if *address == registers::REG_MOTOR0_TYPE && data == &[MotorType::None as u8]
        )));
        assert!(!cmds.iter().any(|c| matches!(
            c,
            WorkerCommand::WriteRegister { address, .. }
                if *address == registers::REG_MOTOR1_TYPE || *address == registers::REG_MOTOR2_TYPE
        )));
        assert!(svc.remove_motor(0x26, 0).is_err());

        // Add back: must reclaim lowest free physical slot 0 before M1 and M2.
        let (readded, _) = svc
            .add_motor(0x26, MotorType::Bldc, Some("Re-added".to_string()))
            .unwrap();
        assert_eq!(readded.slot, 0);
        let slots: Vec<usize> = svc.motors.iter().map(|m| m.slot).collect();
        assert_eq!(slots, vec![0, 1, 2]);
    }
}
