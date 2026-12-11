//! Joints & Kinematics domain service (Single, Differential, Parallel 2-DOF/3-DOF, Homing, Drive).

use serde::{Deserialize, Serialize};

use crate::engine::worker::{HomingStrategy, WorkerCommand};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum JointKind {
    Single,
    Differential,
    Parallel2Dof,
    Parallel3Dof,
}

impl JointKind {
    pub fn from_str_name(raw: &str) -> Result<Self, String> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "single" | "1dof" => Ok(Self::Single),
            "differential" | "diff" => Ok(Self::Differential),
            "parallel_2dof" | "parallel2dof" | "2dof" => Ok(Self::Parallel2Dof),
            "parallel_3dof" | "parallel3dof" | "3dof" => Ok(Self::Parallel3Dof),
            other => Err(format!(
                "Unknown joint kind '{other}'. Expected single, differential, parallel_2dof, or parallel_3dof"
            )),
        }
    }

    pub fn required_motors(self) -> usize {
        match self {
            Self::Single => 1,
            Self::Differential | Self::Parallel2Dof => 2,
            Self::Parallel3Dof => 3,
        }
    }

    pub fn coupling_mask(self) -> u8 {
        match self {
            Self::Single => 0,
            Self::Differential => 1,
            Self::Parallel2Dof => 2,
            Self::Parallel3Dof => 3,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct JointDefinition {
    pub index: usize,
    pub name: String,
    pub kind: JointKind,
    pub motor_slots: Vec<usize>,
    pub gear_ratio: f32,
    pub diff_matrix: [f32; 4],
    pub linkage_lengths_mm: [f32; 4],
    pub soft_min_deg: f32,
    pub soft_max_deg: f32,
    pub homing_offset_rad: f32,
    pub homed: bool,
    pub homing_status: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct JointConfigInput {
    pub index: Option<usize>,
    pub name: String,
    pub kind: JointKind,
    pub motor_slots: Vec<usize>,
    pub gear_ratio: f32,
    pub diff_matrix: Option<[f32; 4]>,
    pub linkage_lengths_mm: Option<[f32; 4]>,
    pub soft_min_deg: f32,
    pub soft_max_deg: f32,
    pub homing_offset_rad: f32,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct JointService {
    pub joints: Vec<JointDefinition>,
}

impl JointService {
    pub fn reconcile_with_motors(&mut self, motor_count: usize) {
        self.joints
            .retain(|j| j.motor_slots.iter().all(|&s| s < motor_count));
        if self.joints.is_empty() && motor_count > 0 {
            for slot in 0..motor_count {
                self.joints.push(JointDefinition {
                    index: slot,
                    name: format!("j{slot}"),
                    kind: JointKind::Single,
                    motor_slots: vec![slot],
                    gear_ratio: 1.0,
                    diff_matrix: [0.5, 0.5, 0.5, -0.5],
                    linkage_lengths_mm: [40.0, 120.0, 40.0, 60.0],
                    soft_min_deg: -180.0,
                    soft_max_deg: 180.0,
                    homing_offset_rad: 0.0,
                    homed: false,
                    homing_status: "unhomed".to_string(),
                });
            }
        }
        for (i, j) in self.joints.iter_mut().enumerate() {
            j.index = i;
        }
    }

    pub fn configure_joint(
        &mut self,
        node_id: u8,
        motor_count: usize,
        input: JointConfigInput,
    ) -> Result<(JointDefinition, Vec<WorkerCommand>), String> {
        let req = input.kind.required_motors();
        if input.motor_slots.len() != req {
            return Err(format!(
                "Joint kind {:?} requires exactly {req} motor slot(s), got {}",
                input.kind,
                input.motor_slots.len()
            ));
        }
        for &slot in &input.motor_slots {
            if slot >= motor_count {
                return Err(format!(
                    "Motor slot M{slot} out of range (only {motor_count} logical motor(s) configured)"
                ));
            }
        }
        let mut sorted = input.motor_slots.clone();
        sorted.sort_unstable();
        sorted.dedup();
        if sorted.len() != input.motor_slots.len() {
            return Err("Joint cannot reference the same motor slot twice".to_string());
        }

        for (idx, existing) in self.joints.iter().enumerate() {
            if input.index == Some(idx) {
                continue;
            }
            for &slot in &input.motor_slots {
                if existing.motor_slots.contains(&slot) {
                    return Err(format!(
                        "Motor slot M{slot} is already assigned to joint J{} ({})",
                        existing.index, existing.name
                    ));
                }
            }
        }

        if input.soft_min_deg >= input.soft_max_deg {
            return Err("soft_min_deg must be strictly less than soft_max_deg".to_string());
        }
        if !input.gear_ratio.is_finite() || input.gear_ratio <= 0.0 {
            return Err("gear_ratio must be positive".to_string());
        }

        let idx = input.index.unwrap_or(self.joints.len());
        let def = JointDefinition {
            index: idx,
            name: input.name,
            kind: input.kind,
            motor_slots: input.motor_slots,
            gear_ratio: input.gear_ratio,
            diff_matrix: input.diff_matrix.unwrap_or([0.5, 0.5, 0.5, -0.5]),
            linkage_lengths_mm: input.linkage_lengths_mm.unwrap_or([40.0, 120.0, 40.0, 60.0]),
            soft_min_deg: input.soft_min_deg,
            soft_max_deg: input.soft_max_deg,
            homing_offset_rad: input.homing_offset_rad,
            homed: false,
            homing_status: "unhomed".to_string(),
        };

        if idx < self.joints.len() {
            self.joints[idx] = def.clone();
        } else {
            self.joints.push(def.clone());
        }

        let mut sensor_map = [0u8, 1, 2, 3];
        for (i, &slot) in def.motor_slots.iter().enumerate().take(4) {
            sensor_map[i] = slot as u8;
        }

        let cmds = vec![WorkerCommand::ApplyJointKinematics {
            node_id,
            coupling_mask: def.kind.coupling_mask(),
            sensor_map,
            gear_ratio: def.gear_ratio,
            diff_matrix: def.diff_matrix,
            linkage_lengths: def.linkage_lengths_mm,
            soft_min_rad: def.soft_min_deg.to_radians(),
            soft_max_rad: def.soft_max_deg.to_radians(),
            homing_offset: def.homing_offset_rad,
        }];

        Ok((def, cmds))
    }

    pub fn remove_joint(&mut self, index: usize) -> Result<JointDefinition, String> {
        if index >= self.joints.len() {
            return Err(format!("Joint index J{index} does not exist"));
        }
        let removed = self.joints.remove(index);
        for (i, j) in self.joints.iter_mut().enumerate() {
            j.index = i;
        }
        Ok(removed)
    }

    pub fn build_homing_command(
        &mut self,
        node_id: u8,
        joint_index: usize,
        strategy: HomingStrategy,
        current_limit_a: f32,
        speed_rad_s: f32,
        margin_deg: f32,
        abort: bool,
    ) -> Result<WorkerCommand, String> {
        let joint = self
            .joints
            .get_mut(joint_index)
            .ok_or_else(|| format!("Joint index J{joint_index} does not exist"))?;
        if abort {
            joint.homing_status = "aborted".to_string();
            return Ok(WorkerCommand::AbortJointHoming {
                node_id,
                joint_index,
                motor_slots: joint.motor_slots.clone(),
            });
        }
        joint.homing_status = "homing".to_string();
        Ok(WorkerCommand::StartJointHoming {
            node_id,
            joint_index,
            motor_slots: joint.motor_slots.clone(),
            gear_ratio: joint.gear_ratio,
            strategy,
            current_limit_a,
            speed_rad_s,
            margin_deg,
        })
    }

    pub fn build_drive_command(
        &self,
        node_id: u8,
        joint_index: usize,
        targets_deg: &[f32],
        velocity_mode: bool,
    ) -> Result<Vec<WorkerCommand>, String> {
        let joint = self
            .joints
            .get(joint_index)
            .ok_or_else(|| format!("Joint index J{joint_index} does not exist"))?;
        let req = joint.kind.required_motors();
        if targets_deg.len() != req {
            return Err(format!(
                "Joint J{joint_index} ({:?}) expects {req} target value(s), got {}",
                joint.kind,
                targets_deg.len()
            ));
        }

        if !velocity_mode {
            for &deg in targets_deg {
                if deg < joint.soft_min_deg || deg > joint.soft_max_deg {
                    return Err(format!(
                        "Target {deg:.1}° outside joint J{joint_index} soft limits [{:.1}°, {:.1}°]",
                        joint.soft_min_deg, joint.soft_max_deg
                    ));
                }
            }
        }

        let targets_rad: Vec<f32> = targets_deg
            .iter()
            .map(|&deg| {
                if velocity_mode {
                    deg
                } else {
                    deg.to_radians()
                }
            })
            .collect();

        Ok(vec![
            WorkerCommand::SetTorqueEnable {
                node_id,
                enable: true,
            },
            WorkerCommand::DriveJointTarget {
                node_id,
                joint_index,
                motor_slots: joint.motor_slots.clone(),
                targets_rad,
                velocity_mode,
            },
        ])
    }

    pub fn record_homing_complete(
        &mut self,
        joint_index: usize,
        success: bool,
        offset_rad: f32,
        min_deg: f32,
        max_deg: f32,
        message: String,
    ) {
        if let Some(j) = self.joints.get_mut(joint_index) {
            j.homed = success;
            j.homing_status = message;
            if success {
                j.homing_offset_rad = offset_rad;
                if min_deg < max_deg {
                    j.soft_min_deg = min_deg;
                    j.soft_max_deg = max_deg;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn enforces_motor_ownership_and_soft_limits() {
        let mut js = JointService::default();
        js.reconcile_with_motors(2);
        assert_eq!(js.joints.len(), 2);

        assert!(js
            .configure_joint(
                1,
                2,
                JointConfigInput {
                    index: None,
                    name: "Conflict".to_string(),
                    kind: JointKind::Single,
                    motor_slots: vec![0],
                    gear_ratio: 1.0,
                    diff_matrix: None,
                    linkage_lengths_mm: None,
                    soft_min_deg: -45.0,
                    soft_max_deg: 45.0,
                    homing_offset_rad: 0.0,
                }
            )
            .is_err());

        assert!(js.build_drive_command(1, 0, &[220.0], false).is_err());
        assert!(js.build_drive_command(1, 0, &[45.0], false).is_ok());
    }
}
