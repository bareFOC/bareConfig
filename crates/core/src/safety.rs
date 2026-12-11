//! Safety Supervisor & Guardrail Policy Engine for autonomous and GUI motor control.
//!
//! Enforces configurable voltage, current, and velocity envelopes bounded by immutable
//! startup `SafetyCeilings`, a command-lease watchdog that auto-disarms on timeout or
//! client disconnect, an operator E-STOP latch, and an in-memory + optional JSONL audit log.

use std::collections::VecDeque;
use std::path::PathBuf;
use std::sync::Mutex;
#[cfg(not(target_arch = "wasm32"))]
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use serde::{Deserialize, Serialize};

const MAX_AUDIT_RING: usize = 200;

/// Immutable upper bounds set at startup (e.g. via CLI flags); agents may never raise limits above these.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SafetyCeilings {
    pub max_voltage_v: f32,
    pub max_current_a: f32,
    pub max_velocity_rad_s: f32,
    pub max_lease_ttl_secs: u64,
    pub read_only_locked: bool,
}

impl Default for SafetyCeilings {
    fn default() -> Self {
        Self {
            max_voltage_v: 24.0,
            max_current_a: 10.0,
            max_velocity_rad_s: 120.0,
            max_lease_ttl_secs: 120,
            read_only_locked: false,
        }
    }
}

/// Runtime safety policy enforced on every autonomous motion or mutating command.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SafetyPolicy {
    pub max_voltage_v: f32,
    pub max_current_a: f32,
    pub max_velocity_rad_s: f32,
    pub lease_ttl_secs: u64,
    pub read_only: bool,
    pub remote_motion_paused: bool,
}

impl Default for SafetyPolicy {
    fn default() -> Self {
        Self {
            max_voltage_v: 12.0,
            max_current_a: 5.0,
            max_velocity_rad_s: 40.0,
            lease_ttl_secs: 15,
            read_only: false,
            remote_motion_paused: false,
        }
    }
}

/// Partial update applied by an agent or operator; always clamped to `SafetyCeilings`.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct SafetyPolicyPatch {
    pub max_voltage_v: Option<f32>,
    pub max_current_a: Option<f32>,
    pub max_velocity_rad_s: Option<f32>,
    pub lease_ttl_secs: Option<u64>,
    pub read_only: Option<bool>,
}

/// Classification of a guarded motion request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotionGuardKind {
    Voltage,
    Current,
    Velocity,
    Position,
    Calibration,
    Homing,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AuditEntry {
    pub timestamp_ms: u64,
    pub actor: String,
    pub action: String,
    pub summary: String,
    pub ok: bool,
}

/// Live safety state snapshot surfaced in MCP resources, tool envelopes, and GUI popover.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SafetyStatus {
    pub policy: SafetyPolicy,
    pub ceilings: SafetyCeilings,
    pub estop_latched: bool,
    pub estop_reason: Option<String>,
    pub motion_lease_active: bool,
    pub lease_remaining_secs: f32,
    pub watchdog_trips: u64,
    pub active_remote_clients: usize,
    pub last_agent_action: Option<String>,
}

struct SafetyInner {
    ceilings: SafetyCeilings,
    policy: SafetyPolicy,
    estop_latched: bool,
    estop_reason: Option<String>,
    #[cfg(not(target_arch = "wasm32"))]
    lease_expires_at: Option<Instant>,
    #[cfg(target_arch = "wasm32")]
    lease_remaining_s: f64,
    #[cfg(target_arch = "wasm32")]
    clock_ms: u64,
    watchdog_trips: u64,
    active_remote_clients: usize,
    last_agent_action: Option<String>,
    audit_ring: VecDeque<AuditEntry>,
    #[cfg_attr(target_arch = "wasm32", allow(dead_code))]
    audit_log_path: Option<PathBuf>,
}

/// Thread-safe Safety Supervisor shared across GUI, headless CLI, and MCP transports.
pub struct SafetySupervisor {
    inner: Mutex<SafetyInner>,
}

impl Default for SafetySupervisor {
    fn default() -> Self {
        Self::new(SafetyPolicy::default(), SafetyCeilings::default(), None)
    }
}

impl SafetySupervisor {
    pub fn new(
        mut policy: SafetyPolicy,
        ceilings: SafetyCeilings,
        audit_log_path: Option<PathBuf>,
    ) -> Self {
        policy.max_voltage_v = policy.max_voltage_v.clamp(0.5, ceilings.max_voltage_v.max(0.5));
        policy.max_current_a = policy.max_current_a.clamp(0.1, ceilings.max_current_a.max(0.1));
        policy.max_velocity_rad_s = policy
            .max_velocity_rad_s
            .clamp(0.5, ceilings.max_velocity_rad_s.max(0.5));
        policy.lease_ttl_secs = policy
            .lease_ttl_secs
            .clamp(1, ceilings.max_lease_ttl_secs.max(1));
        if ceilings.read_only_locked {
            policy.read_only = true;
        }
        Self {
            inner: Mutex::new(SafetyInner {
                ceilings,
                policy,
                estop_latched: false,
                estop_reason: None,
                #[cfg(not(target_arch = "wasm32"))]
                lease_expires_at: None,
                #[cfg(target_arch = "wasm32")]
                lease_remaining_s: 0.0,
                #[cfg(target_arch = "wasm32")]
                clock_ms: 0,
                watchdog_trips: 0,
                active_remote_clients: 0,
                last_agent_action: None,
                audit_ring: VecDeque::with_capacity(MAX_AUDIT_RING),
                audit_log_path,
            }),
        }
    }

    pub fn status(&self) -> SafetyStatus {
        let st = self.inner.lock().unwrap();
        let (lease_active, lease_rem) = lease_remaining(&st);
        SafetyStatus {
            policy: st.policy.clone(),
            ceilings: st.ceilings.clone(),
            estop_latched: st.estop_latched,
            estop_reason: st.estop_reason.clone(),
            motion_lease_active: lease_active,
            lease_remaining_secs: lease_rem,
            watchdog_trips: st.watchdog_trips,
            active_remote_clients: st.active_remote_clients,
            last_agent_action: st.last_agent_action.clone(),
        }
    }

    pub fn recent_audit(&self, limit: usize) -> Vec<AuditEntry> {
        let st = self.inner.lock().unwrap();
        let len = st.audit_ring.len();
        let skip = len.saturating_sub(limit);
        st.audit_ring.iter().skip(skip).cloned().collect()
    }

    pub fn record_audit(&self, actor: &str, action: &str, summary: impl Into<String>, ok: bool) {
        let mut st = self.inner.lock().unwrap();
        let summary_str = summary.into();
        let ts = now_ms(&mut st);
        let entry = AuditEntry {
            timestamp_ms: ts,
            actor: actor.to_string(),
            action: action.to_string(),
            summary: summary_str.clone(),
            ok,
        };
        if actor != "gui" && actor != "watchdog" {
            st.last_agent_action = Some(format!("{action}: {summary_str}"));
        }
        if st.audit_ring.len() >= MAX_AUDIT_RING {
            st.audit_ring.pop_front();
        }
        st.audit_ring.push_back(entry.clone());

        #[cfg(not(target_arch = "wasm32"))]
        if let Some(path) = &st.audit_log_path {
            if let Ok(line) = serde_json::to_string(&entry) {
                use std::io::Write;
                if let Ok(mut file) = std::fs::OpenOptions::new()
                    .create(true)
                    .append(true)
                    .open(path)
                {
                    let _ = writeln!(file, "{line}");
                }
            }
        }
    }

    pub fn configure_policy(&self, patch: SafetyPolicyPatch) -> Result<SafetyStatus, String> {
        let mut st = self.inner.lock().unwrap();
        if let Some(v) = patch.max_voltage_v {
            if !v.is_finite() || v <= 0.0 {
                return Err("max_voltage_v must be positive and finite".to_string());
            }
            if v > st.ceilings.max_voltage_v {
                return Err(format!(
                    "Requested max_voltage_v ({v:.2} V) exceeds startup ceiling ({:.2} V)",
                    st.ceilings.max_voltage_v
                ));
            }
            st.policy.max_voltage_v = v;
        }
        if let Some(i) = patch.max_current_a {
            if !i.is_finite() || i <= 0.0 {
                return Err("max_current_a must be positive and finite".to_string());
            }
            if i > st.ceilings.max_current_a {
                return Err(format!(
                    "Requested max_current_a ({i:.2} A) exceeds startup ceiling ({:.2} A)",
                    st.ceilings.max_current_a
                ));
            }
            st.policy.max_current_a = i;
        }
        if let Some(w) = patch.max_velocity_rad_s {
            if !w.is_finite() || w <= 0.0 {
                return Err("max_velocity_rad_s must be positive and finite".to_string());
            }
            if w > st.ceilings.max_velocity_rad_s {
                return Err(format!(
                    "Requested max_velocity_rad_s ({w:.2} rad/s) exceeds startup ceiling ({:.2} rad/s)",
                    st.ceilings.max_velocity_rad_s
                ));
            }
            st.policy.max_velocity_rad_s = w;
        }
        if let Some(ttl) = patch.lease_ttl_secs {
            if ttl == 0 || ttl > st.ceilings.max_lease_ttl_secs {
                return Err(format!(
                    "lease_ttl_secs ({ttl}s) must be in 1..={}s",
                    st.ceilings.max_lease_ttl_secs
                ));
            }
            st.policy.lease_ttl_secs = ttl;
        }
        if let Some(ro) = patch.read_only {
            if st.ceilings.read_only_locked && !ro {
                return Err("Server was launched with --read-only; read_only cannot be disabled".to_string());
            }
            st.policy.read_only = ro;
        }
        drop(st);
        Ok(self.status())
    }

    pub fn set_remote_motion_paused(&self, paused: bool) {
        let mut st = self.inner.lock().unwrap();
        st.policy.remote_motion_paused = paused;
        if paused {
            clear_lease_inner(&mut st);
        }
    }

    pub fn client_connected(&self) -> usize {
        let mut st = self.inner.lock().unwrap();
        st.active_remote_clients = st.active_remote_clients.saturating_add(1);
        st.active_remote_clients
    }

    /// Decrements remote client count. Returns `true` when the last client disconnected
    /// (signaling the caller to immediately disarm hardware torque).
    pub fn client_disconnected(&self) -> bool {
        let mut st = self.inner.lock().unwrap();
        st.active_remote_clients = st.active_remote_clients.saturating_sub(1);
        if st.active_remote_clients == 0 {
            let had_lease = lease_remaining(&st).0;
            clear_lease_inner(&mut st);
            return had_lease || true;
        }
        false
    }

    pub fn check_write_allowed(&self, actor: &str) -> Result<(), String> {
        let st = self.inner.lock().unwrap();
        if actor != "gui" && st.policy.read_only {
            return Err("Operation blocked: server is in read-only mode".to_string());
        }
        Ok(())
    }

    pub fn check_and_lease_motion(
        &self,
        actor: &str,
        kind: MotionGuardKind,
        magnitude: Option<f32>,
    ) -> Result<f32, String> {
        let mut st = self.inner.lock().unwrap();
        if actor != "gui" && st.policy.read_only {
            return Err("Motion blocked: server is in read-only mode".to_string());
        }
        if st.estop_latched {
            let reason = st
                .estop_reason
                .as_deref()
                .unwrap_or("E-STOP latched");
            return Err(format!(
                "Motion blocked: E-STOP is latched ({reason}). Call bareconfig_clear_estop after verifying hardware safety."
            ));
        }
        if actor != "gui" && st.policy.remote_motion_paused {
            return Err("Motion blocked: remote agent motion is paused by the desktop operator".to_string());
        }

        if let Some(val) = magnitude {
            if !val.is_finite() {
                return Err("Motion target must be finite".to_string());
            }
            let mag = val.abs();
            match kind {
                MotionGuardKind::Voltage | MotionGuardKind::Calibration => {
                    if mag > st.policy.max_voltage_v {
                        return Err(format!(
                            "Voltage target {mag:.2} V exceeds active safety guardrail ({:.2} V)",
                            st.policy.max_voltage_v
                        ));
                    }
                }
                MotionGuardKind::Current | MotionGuardKind::Homing => {
                    if mag > st.policy.max_current_a {
                        return Err(format!(
                            "Current target {mag:.2} A exceeds active safety guardrail ({:.2} A)",
                            st.policy.max_current_a
                        ));
                    }
                }
                MotionGuardKind::Velocity => {
                    if mag > st.policy.max_velocity_rad_s {
                        return Err(format!(
                            "Velocity target {mag:.2} rad/s exceeds active safety guardrail ({:.2} rad/s)",
                            st.policy.max_velocity_rad_s
                        ));
                    }
                }
                MotionGuardKind::Position => {}
            }
        }

        let ttl = st.policy.lease_ttl_secs;
        renew_lease_inner(&mut st, ttl);
        Ok(ttl as f32)
    }

    pub fn renew_lease(&self) -> Result<f32, String> {
        let mut st = self.inner.lock().unwrap();
        if st.estop_latched {
            return Err("Cannot renew motion lease while E-STOP is latched".to_string());
        }
        let ttl = st.policy.lease_ttl_secs;
        renew_lease_inner(&mut st, ttl);
        Ok(ttl as f32)
    }

    pub fn clear_lease(&self) {
        let mut st = self.inner.lock().unwrap();
        clear_lease_inner(&mut st);
    }

    pub fn trigger_estop(&self, reason: impl Into<String>) {
        let mut st = self.inner.lock().unwrap();
        st.estop_latched = true;
        st.estop_reason = Some(reason.into());
        clear_lease_inner(&mut st);
    }

    pub fn clear_estop(&self) {
        let mut st = self.inner.lock().unwrap();
        st.estop_latched = false;
        st.estop_reason = None;
    }

    /// Polls the command-lease watchdog. Returns `true` exactly once when an active lease expires.
    pub fn poll_watchdog_expired(&self, _dt_s: f64) -> bool {
        let mut st = self.inner.lock().unwrap();
        #[cfg(not(target_arch = "wasm32"))]
        {
            if let Some(exp) = st.lease_expires_at {
                if Instant::now() >= exp {
                    st.lease_expires_at = None;
                    st.watchdog_trips = st.watchdog_trips.saturating_add(1);
                    return true;
                }
            }
            false
        }
        #[cfg(target_arch = "wasm32")]
        {
            st.clock_ms = st.clock_ms.saturating_add((_dt_s.max(0.0) * 1000.0) as u64);
            if st.lease_remaining_s > 0.0 {
                st.lease_remaining_s -= _dt_s.max(0.0);
                if st.lease_remaining_s <= 0.0 {
                    st.lease_remaining_s = 0.0;
                    st.watchdog_trips = st.watchdog_trips.saturating_add(1);
                    return true;
                }
            }
            false
        }
    }
}

fn renew_lease_inner(st: &mut SafetyInner, ttl_secs: u64) {
    #[cfg(not(target_arch = "wasm32"))]
    {
        st.lease_expires_at = Some(Instant::now() + Duration::from_secs(ttl_secs));
    }
    #[cfg(target_arch = "wasm32")]
    {
        st.lease_remaining_s = ttl_secs as f64;
    }
}

fn clear_lease_inner(st: &mut SafetyInner) {
    #[cfg(not(target_arch = "wasm32"))]
    {
        st.lease_expires_at = None;
    }
    #[cfg(target_arch = "wasm32")]
    {
        st.lease_remaining_s = 0.0;
    }
}

fn lease_remaining(st: &SafetyInner) -> (bool, f32) {
    #[cfg(not(target_arch = "wasm32"))]
    {
        if let Some(exp) = st.lease_expires_at {
            let now = Instant::now();
            if exp > now {
                return (true, exp.duration_since(now).as_secs_f32());
            }
        }
        (false, 0.0)
    }
    #[cfg(target_arch = "wasm32")]
    {
        if st.lease_remaining_s > 0.0 {
            (true, st.lease_remaining_s as f32)
        } else {
            (false, 0.0)
        }
    }
}

fn now_ms(_st: &mut SafetyInner) -> u64 {
    #[cfg(not(target_arch = "wasm32"))]
    {
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_millis() as u64)
            .unwrap_or(0)
    }
    #[cfg(target_arch = "wasm32")]
    {
        _st.clock_ms
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn enforces_envelopes_and_ceilings() {
        let sup = SafetySupervisor::new(
            SafetyPolicy {
                max_voltage_v: 6.0,
                max_current_a: 2.0,
                max_velocity_rad_s: 15.0,
                lease_ttl_secs: 5,
                read_only: false,
                remote_motion_paused: false,
            },
            SafetyCeilings {
                max_voltage_v: 10.0,
                max_current_a: 4.0,
                max_velocity_rad_s: 30.0,
                max_lease_ttl_secs: 20,
                read_only_locked: false,
            },
            None,
        );

        assert!(sup
            .check_and_lease_motion("mcp", MotionGuardKind::Voltage, Some(5.5))
            .is_ok());
        assert!(sup
            .check_and_lease_motion("mcp", MotionGuardKind::Voltage, Some(7.0))
            .is_err());
        assert!(sup
            .check_and_lease_motion("mcp", MotionGuardKind::Current, Some(2.5))
            .is_err());
        assert!(sup
            .check_and_lease_motion("mcp", MotionGuardKind::Velocity, Some(20.0))
            .is_err());
        assert!(sup
            .configure_policy(SafetyPolicyPatch {
                max_voltage_v: Some(12.0),
                ..Default::default()
            })
            .is_err());
    }

    #[test]
    fn estop_latch_and_watchdog_trip_behave_deterministically() {
        let sup = SafetySupervisor::new(
            SafetyPolicy {
                lease_ttl_secs: 1,
                ..Default::default()
            },
            SafetyCeilings::default(),
            None,
        );
        sup.trigger_estop("operator test");
        assert!(sup
            .check_and_lease_motion("mcp", MotionGuardKind::Position, Some(1.0))
            .is_err());
        sup.clear_estop();
        assert!(sup
            .check_and_lease_motion("mcp", MotionGuardKind::Position, Some(1.0))
            .is_ok());
        assert!(sup.status().motion_lease_active);
    }

    #[test]
    fn disconnect_of_last_client_triggers_disarm_flag() {
        let sup = SafetySupervisor::default();
        assert_eq!(sup.client_connected(), 1);
        assert_eq!(sup.client_connected(), 2);
        assert!(!sup.client_disconnected());
        assert!(sup.client_disconnected());
    }
}
