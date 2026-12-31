//! Headless, frontend-agnostic domain services and shared `WorkbenchSession`.

pub mod cfg;
pub mod flash;
pub mod health;
pub mod host_calib;
pub mod joints;
pub mod motors;
pub mod session;

pub use cfg::{
    check_cfg_pins, normalize_pin_name, patch_cfg_section_key, summarize_board_cfg,
    validate_cfg_text, BoardCfgSummary, PinAssignment, PinCheckReport, PinConflict,
};
pub use flash::{execute_flash, FlashBackend, FlashReport, FlashRequest};
pub use health::{
    decode_active_faults, decode_board_health, decode_board_health_multibus, decode_fault_history,
    decode_safety_limits, encode_safety_limits_patch, BoardHealthSnapshot, DecodedFault,
    FaultHistoryEntry, HardwareCapabilitiesView, SafetyLimitsConfig, SafetyLimitsPatch,
};
pub use host_calib::{
    compass_2dof_vectors, evaluate_1dof_span, evaluate_2dof_envelope, run_host_calib_1dof,
    run_host_calib_1dof_lut, run_host_calib_2dof, trim_sweep_leg, validate_1dof_lut_config,
    HostCalib1DConfig, HostCalib1DLutConfig, HostCalib1DLutReport, HostCalib1DReport,
    HostCalib2DConfig, HostCalib2DPoint, HostCalib2DReport,
};
pub use joints::{
    coupling_mask_for_pair, first_coupled_motor_slot, JointConfigInput, JointDefinition, JointKind,
    JointService, COUPLING_PAIRS,
};
pub use motors::{
    parse_motor_type, LogicalMotorView, MotorBankSnapshot, MotorService, MotorUpdatePatch,
    SensorBusConfig, SensorPortView,
};
pub use session::{
    analyze_step_samples, i2c_proxy_status_label, AlignmentReport, BoundaryLut2DRay,
    BoundaryLut2DSnapshot, Calib2DCommandResult, ConnectionSnapshot, DiscoveredNodeView,
    I2cProxyResult, LoopTuningPatch, MotionCommandInput, RegisterViewEntry, SensorBusPatch,
    SessionConfig, SessionEvent, SessionStatusSnapshot, StepBenchmarkReport, TelemetrySnapshot,
    WorkbenchSession,
};
