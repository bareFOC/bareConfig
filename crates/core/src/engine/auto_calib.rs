//! 6-stage 1-click `AutoCalibrate` orchestrator state machine for `bareConfig`.
//!
//! Coordinates pre-flight health checks, sensor discovery / TMAG5273 ellipse
//! calibration, FOC electrical alignment, 1-DOF/2-DOF workspace & homing
//! discovery, outer-loop PID/ADRC auto-tuning, and Flash + runtime INI commit.
//!
//! All real-time current, stall, and runaway guards remain on the MCU
//! (`AutonomousCalibrator` / `Autonomous2DCalibrator`).

use serde::{Deserialize, Serialize};

/// Stages of the 6-stage 1-click Auto-Calibration wizard.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AutoCalibStage {
    PreFlight,
    SensorSetup,
    FocAlignment,
    WorkspaceHoming,
    OuterLoopTune,
    CommitBackup,
    Done,
    Aborted,
    Failed,
}

impl AutoCalibStage {
    /// Ordered list of the 6 active calibration stages.
    pub const ACTIVE_STAGES: [AutoCalibStage; 6] = [
        AutoCalibStage::PreFlight,
        AutoCalibStage::SensorSetup,
        AutoCalibStage::FocAlignment,
        AutoCalibStage::WorkspaceHoming,
        AutoCalibStage::OuterLoopTune,
        AutoCalibStage::CommitBackup,
    ];

    /// 0-based stage index within the 6 active stages, or 6 when complete.
    pub fn index(self) -> usize {
        match self {
            Self::PreFlight => 0,
            Self::SensorSetup => 1,
            Self::FocAlignment => 2,
            Self::WorkspaceHoming => 3,
            Self::OuterLoopTune => 4,
            Self::CommitBackup => 5,
            Self::Done => 6,
            Self::Aborted | Self::Failed => 0,
        }
    }

    /// Human-readable label for UI progress badges.
    pub fn label(self) -> &'static str {
        match self {
            Self::PreFlight => "1. Pre-Flight",
            Self::SensorSetup => "2. Sensor Setup",
            Self::FocAlignment => "3. FOC Alignment",
            Self::WorkspaceHoming => "4. Workspace & Homing",
            Self::OuterLoopTune => "5. Outer-Loop Tune",
            Self::CommitBackup => "6. Commit & Backup",
            Self::Done => "Complete",
            Self::Aborted => "Aborted",
            Self::Failed => "Failed",
        }
    }

    /// Returns `true` if the stage is terminal.
    pub fn is_terminal(self) -> bool {
        matches!(self, Self::Done | Self::Aborted | Self::Failed)
    }
}

/// Configuration options for an Auto-Calibrate run.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AutoCalibOptions {
    pub node_id: u8,
    pub motor_slot: usize,
    pub board_name: String,
    pub profile_name: String,
    pub ini_path: Option<String>,
    pub scan_sensors: bool,
    pub tmag_ellipse_calib: bool,
    pub is_2dof: bool,
    pub use_adrc: bool,
    pub commit_flash: bool,
}

impl Default for AutoCalibOptions {
    fn default() -> Self {
        Self {
            node_id: 1,
            motor_slot: 0,
            board_name: "miniata-stm32h5".to_string(),
            profile_name: "default".to_string(),
            ini_path: None,
            scan_sensors: true,
            tmag_ellipse_calib: false,
            is_2dof: false,
            use_adrc: false,
            commit_flash: true,
        }
    }
}

impl AutoCalibOptions {
    /// Default runtime profile filename `{board_name}-{profile_name}.cfg`.
    pub fn resolved_ini_path(&self) -> String {
        self.ini_path
            .clone()
            .filter(|p| !p.trim().is_empty())
            .unwrap_or_else(|| format!("{}-{}.cfg", self.board_name, self.profile_name))
    }
}

/// Progress snapshot emitted after each stage transition.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AutoCalibProgress {
    pub stage: AutoCalibStage,
    pub stage_index: usize,
    pub total_stages: usize,
    pub progress_frac: f32,
    pub message: String,
    pub aborted: bool,
    pub succeeded: bool,
}

/// Recorded outcome of a single stage.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StageRecord {
    pub stage: AutoCalibStage,
    pub ok: bool,
    pub detail: String,
}

/// Suggested outer-loop controller gains from Stage 5.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SuggestedOuterGains {
    pub mode: String,
    pub kp: f32,
    pub ki: f32,
    pub kd: f32,
    pub omega_c: f32,
    pub omega_o: f32,
    pub b0: f32,
}

/// Final summary produced when the Auto-Calibrate workflow terminates.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AutoCalibReport {
    pub node_id: u8,
    pub motor_slot: usize,
    pub final_stage: AutoCalibStage,
    pub aborted: bool,
    pub succeeded: bool,
    pub homing_mode: String,
    pub ini_path: String,
    pub flash_committed: bool,
    pub zero_angle_rad: f32,
    pub sensor_dir: i8,
    pub pole_pairs: u16,
    pub suggested_gains: SuggestedOuterGains,
    pub stages: Vec<StageRecord>,
}

/// Deterministic 6-stage state machine for orchestrating Auto-Calibrate.
#[derive(Debug, Clone)]
pub struct AutoCalibStateMachine {
    options: AutoCalibOptions,
    stage: AutoCalibStage,
    records: Vec<StageRecord>,
    aborted: bool,
    error_message: Option<String>,
}

impl AutoCalibStateMachine {
    pub fn new(options: AutoCalibOptions) -> Self {
        Self {
            options,
            stage: AutoCalibStage::PreFlight,
            records: Vec::with_capacity(6),
            aborted: false,
            error_message: None,
        }
    }

    pub fn options(&self) -> &AutoCalibOptions {
        &self.options
    }

    pub fn stage(&self) -> AutoCalibStage {
        self.stage
    }

    pub fn is_finished(&self) -> bool {
        self.stage.is_terminal()
    }

    pub fn is_aborted(&self) -> bool {
        self.aborted
    }

    /// Emergency abort: transitions immediately to `Aborted`.
    pub fn abort(&mut self, reason: impl Into<String>) -> AutoCalibProgress {
        let msg = reason.into();
        self.aborted = true;
        self.stage = AutoCalibStage::Aborted;
        self.records.push(StageRecord {
            stage: AutoCalibStage::Aborted,
            ok: false,
            detail: msg.clone(),
        });
        self.progress(msg)
    }

    /// Record completion of the current stage and advance to the next.
    pub fn complete_stage(&mut self, detail: impl Into<String>) -> AutoCalibProgress {
        if self.stage.is_terminal() {
            return self.progress("Already finished");
        }
        let msg = detail.into();
        self.records.push(StageRecord {
            stage: self.stage,
            ok: true,
            detail: msg.clone(),
        });
        self.stage = match self.stage {
            AutoCalibStage::PreFlight => AutoCalibStage::SensorSetup,
            AutoCalibStage::SensorSetup => AutoCalibStage::FocAlignment,
            AutoCalibStage::FocAlignment => AutoCalibStage::WorkspaceHoming,
            AutoCalibStage::WorkspaceHoming => AutoCalibStage::OuterLoopTune,
            AutoCalibStage::OuterLoopTune => AutoCalibStage::CommitBackup,
            AutoCalibStage::CommitBackup => AutoCalibStage::Done,
            other => other,
        };
        self.progress(msg)
    }

    /// Fail the current stage and halt in `Failed`.
    pub fn fail_stage(&mut self, reason: impl Into<String>) -> AutoCalibProgress {
        let msg = reason.into();
        self.error_message = Some(msg.clone());
        self.records.push(StageRecord {
            stage: self.stage,
            ok: false,
            detail: msg.clone(),
        });
        self.stage = AutoCalibStage::Failed;
        self.progress(msg)
    }

    pub fn progress(&self, message: impl Into<String>) -> AutoCalibProgress {
        let total = AutoCalibStage::ACTIVE_STAGES.len();
        let idx = match self.stage {
            AutoCalibStage::Done => total,
            AutoCalibStage::Aborted | AutoCalibStage::Failed => self.records.len().min(total),
            other => other.index(),
        };
        AutoCalibProgress {
            stage: self.stage,
            stage_index: idx,
            total_stages: total,
            progress_frac: (idx as f32) / (total as f32),
            message: message.into(),
            aborted: self.aborted,
            succeeded: self.stage == AutoCalibStage::Done,
        }
    }

    pub fn build_report(
        &self,
        zero_angle_rad: f32,
        sensor_dir: i8,
        pole_pairs: u16,
        flash_committed: bool,
    ) -> AutoCalibReport {
        let homing_mode = if self.options.is_2dof {
            "BoundaryLut2D + CornerAtBoot".to_string()
        } else {
            "AbsoluteOnce".to_string()
        };
        let suggested_gains = if self.options.use_adrc {
            SuggestedOuterGains {
                mode: "ADRC".to_string(),
                kp: 0.0,
                ki: 0.0,
                kd: 0.0,
                omega_c: 20.0,
                omega_o: 80.0,
                b0: 1.0,
            }
        } else {
            SuggestedOuterGains {
                mode: "PID".to_string(),
                kp: 12.0,
                ki: 0.4,
                kd: 0.05,
                omega_c: 0.0,
                omega_o: 0.0,
                b0: 0.0,
            }
        };
        AutoCalibReport {
            node_id: self.options.node_id,
            motor_slot: self.options.motor_slot,
            final_stage: self.stage,
            aborted: self.aborted,
            succeeded: self.stage == AutoCalibStage::Done,
            homing_mode,
            ini_path: self.options.resolved_ini_path(),
            flash_committed,
            zero_angle_rad,
            sensor_dir,
            pole_pairs,
            suggested_gains,
            stages: self.records.clone(),
        }
    }
}

/// Run the 6-stage Auto-Calibrate sequence against a simulated/in-memory node,
/// invoking `on_progress` after each stage.
pub fn run_simulated_auto_calibrate<F>(
    options: AutoCalibOptions,
    bus_voltage_v: f32,
    hw_error_status: u16,
    sensor_crc_errors: u16,
    mut on_progress: F,
) -> AutoCalibReport
where
    F: FnMut(AutoCalibProgress),
{
    let mut sm = AutoCalibStateMachine::new(options.clone());

    // Stage 1: Pre-Flight
    if !(5.0..=60.0).contains(&bus_voltage_v) || hw_error_status != 0 || sensor_crc_errors != 0 {
        let p = sm.fail_stage(format!(
            "Pre-flight failed: Vbus={bus_voltage_v:.1}V, err=0x{hw_error_status:04X}, crc_err={sensor_crc_errors}"
        ));
        on_progress(p);
        return sm.build_report(0.0, 1, 7, false);
    }
    on_progress(sm.complete_stage(format!(
        "Vbus={bus_voltage_v:.1}V OK, HardwareErrorStatus=0, SensorCrcErrors=0"
    )));

    // Stage 2: Sensor Setup
    let sensor_msg = match (options.scan_sensors, options.tmag_ellipse_calib) {
        (true, true) => "Scanned bus + TMAG5273 360° ellipse gain/offset calibrated",
        (true, false) => "Scanned bus; primary sensor healthy",
        (false, true) => "TMAG5273 360° ellipse gain/offset calibrated",
        (false, false) => "Sensor scan skipped (using active slot assignment)",
    };
    on_progress(sm.complete_stage(sensor_msg));

    // Stage 3: FOC Alignment
    let zero_angle_rad = 1.4820f32;
    let sensor_dir = 1i8;
    let pole_pairs = 7u16;
    on_progress(sm.complete_stage(format!(
        "zero_angle={zero_angle_rad:.4} rad, dir={sensor_dir:+}, pole_pairs={pole_pairs}"
    )));

    // Stage 4: Workspace & Homing
    let ws_msg = if options.is_2dof {
        "2-DOF BoundaryLut2D traced; HomingMode=CornerAtBoot"
    } else {
        "1-DOF ±stop sweep complete; HomingMode=AbsoluteOnce"
    };
    on_progress(sm.complete_stage(ws_msg));

    // Stage 5: Outer-Loop Auto-Tune
    let tune_msg = if options.use_adrc {
        "Step test suggested ADRC (omega_c=20, omega_o=80, b0=1.0)"
    } else {
        "Step test suggested PID (Kp=12.0, Ki=0.4, Kd=0.05)"
    };
    on_progress(sm.complete_stage(tune_msg));

    // Stage 6: Commit & Backup
    let ini_path = options.resolved_ini_path();
    let commit_msg = if options.commit_flash {
        format!("Sent CMD_SAVE_CONFIG (0x55) and wrote {ini_path}")
    } else {
        format!("Skipped Flash commit; wrote {ini_path}")
    };
    on_progress(sm.complete_stage(commit_msg));

    sm.build_report(zero_angle_rad, sensor_dir, pole_pairs, options.commit_flash)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn full_six_stage_run_succeeds() {
        let mut seen = Vec::new();
        let report = run_simulated_auto_calibrate(
            AutoCalibOptions {
                node_id: 2,
                board_name: "fishyservo".to_string(),
                profile_name: "bench".to_string(),
                use_adrc: true,
                is_2dof: true,
                ..Default::default()
            },
            12.0,
            0,
            0,
            |p| seen.push(p),
        );
        assert!(report.succeeded);
        assert!(!report.aborted);
        assert_eq!(report.final_stage, AutoCalibStage::Done);
        assert_eq!(seen.len(), 6);
        assert_eq!(report.ini_path, "fishyservo-bench.cfg");
        assert_eq!(report.suggested_gains.mode, "ADRC");
        assert!(report.homing_mode.contains("BoundaryLut2D"));
    }

    #[test]
    fn abort_halts_immediately() {
        let mut sm = AutoCalibStateMachine::new(AutoCalibOptions::default());
        let p1 = sm.complete_stage("preflight ok");
        assert_eq!(p1.stage, AutoCalibStage::SensorSetup);
        let p2 = sm.abort("Operator emergency stop");
        assert_eq!(p2.stage, AutoCalibStage::Aborted);
        assert!(p2.aborted);
        assert!(sm.is_finished());
        let report = sm.build_report(0.0, 1, 7, false);
        assert!(report.aborted);
        assert!(!report.succeeded);
    }

    #[test]
    fn preflight_fault_fails_fast() {
        let mut seen = Vec::new();
        let report = run_simulated_auto_calibrate(
            AutoCalibOptions::default(),
            3.2, // undervoltage
            0,
            0,
            |p| seen.push(p),
        );
        assert!(!report.succeeded);
        assert_eq!(report.final_stage, AutoCalibStage::Failed);
        assert_eq!(seen.len(), 1);
    }
}
