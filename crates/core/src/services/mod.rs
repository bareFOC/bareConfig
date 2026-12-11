//! Headless, frontend-agnostic domain services and shared `WorkbenchSession`.

pub mod cfg;
pub mod flash;
pub mod health;
pub mod joints;
pub mod motors;
pub mod session;

pub use cfg::{
    check_cfg_pins, normalize_pin_name, patch_cfg_section_key, summarize_board_cfg,
    validate_cfg_text, BoardCfgSummary, PinAssignment, PinCheckReport, PinConflict,
};
pub use flash::{execute_flash, FlashBackend, FlashReport, FlashRequest};
pub use health::{
    decode_active_faults, decode_board_health, decode_fault_history, decode_safety_limits,
    encode_safety_limits_patch, BoardHealthSnapshot, DecodedFault, FaultHistoryEntry,
    HardwareCapabilitiesView, SafetyLimitsConfig, SafetyLimitsPatch,
};
pub use joints::{JointConfigInput, JointDefinition, JointKind, JointService};
pub use motors::{
    parse_motor_type, LogicalMotorView, MotorBankSnapshot, MotorService, MotorUpdatePatch,
    SensorBusConfig, SensorPortView,
};
pub use session::{
    analyze_step_samples, AlignmentReport, ConnectionSnapshot, DiscoveredNodeView, LoopTuningPatch,
    MotionCommandInput, RegisterViewEntry, SensorBusPatch, SessionConfig, SessionEvent,
    SessionStatusSnapshot, StepBenchmarkReport, TelemetrySnapshot, WorkbenchSession,
};
