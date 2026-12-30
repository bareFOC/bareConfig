//! Host-driven voltage + angle-sensor 1-DOF and 2-DOF calibration service.
//!
//! Runs completely on the host over any `WorkbenchSession` transport (I2C, I3C,
//! UART MultiBus, ESP32-S3 passthrough, etc.) using pure voltage torque mode
//! (`MB_CONTROL_MODE = 0`) and live sensor angle / 3D Hall feedback — no current
//! limit dependency and zero extra MCU flash footprint.
//!
//! Firmware safety limits (`max_voltage`, thermal/OC trips, E-STOP) remain
//! enforced locally on the board at all times.

use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};

use crate::engine::registers;
use crate::services::session::WorkbenchSession;

/// Configuration for host-driven 1-DOF voltage + angle-sensor endpoint calibration.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HostCalib1DConfig {
    pub node_id: Option<u8>,
    pub motor_slot: u8,
    pub probe_voltage_v: f32,
    pub stall_delta_rad: f32,
    pub stall_hold_ms: u64,
    pub min_travel_ms: u64,
    pub max_seek_ms: u64,
    pub poll_interval_ms: u64,
    pub min_span_deg: f32,
    pub max_span_deg: f32,
    pub retract_ms: u64,
    pub apply_limits: bool,
    pub save_nvm: bool,
}

impl Default for HostCalib1DConfig {
    fn default() -> Self {
        Self {
            node_id: None,
            motor_slot: 0,
            probe_voltage_v: 7.0,
            stall_delta_rad: 0.03,
            stall_hold_ms: 450,
            min_travel_ms: 500,
            max_seek_ms: 5000,
            poll_interval_ms: 120,
            min_span_deg: 15.0,
            max_span_deg: 360.0,
            retract_ms: 250,
            apply_limits: true,
            save_nvm: true,
        }
    }
}

/// Result of a host-driven 1-DOF endpoint calibration sweep.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HostCalib1DReport {
    pub node_id: u8,
    pub motor_slot: u8,
    pub probe_voltage_v: f32,
    pub min_angle_rad: Option<f32>,
    pub max_angle_rad: Option<f32>,
    pub neg_raw_rad: Option<f32>,
    pub pos_raw_rad: Option<f32>,
    pub span_rad: Option<f32>,
    pub span_deg: Option<f32>,
    pub min_bus_voltage_v: Option<f32>,
    pub samples_neg: usize,
    pub samples_pos: usize,
    pub limits_applied: bool,
    pub nvm_saved: bool,
    pub valid: bool,
    pub error: Option<String>,
}

/// One perimeter sample recorded during host-driven 2-DOF calibration.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HostCalib2DPoint {
    pub dir_deg: f32,
    pub volts_a: f32,
    pub volts_b: f32,
    pub bx_mt: f32,
    pub by_mt: f32,
    pub bz_mt: f32,
    pub norm_mt: f32,
}

/// Configuration for host-driven 2-DOF voltage + 3D Hall envelope calibration.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HostCalib2DConfig {
    pub node_id: Option<u8>,
    pub motor_a: u8,
    pub motor_b: u8,
    pub sensor_slot: u8,
    pub probe_voltage_v: f32,
    pub num_directions: usize,
    pub stall_delta_mt: f32,
    pub stall_hold_ms: u64,
    pub min_travel_ms: u64,
    pub max_seek_ms: u64,
    pub poll_interval_ms: u64,
    pub min_span_mt: f32,
}

impl Default for HostCalib2DConfig {
    fn default() -> Self {
        Self {
            node_id: None,
            motor_a: 1,
            motor_b: 2,
            sensor_slot: 0,
            probe_voltage_v: 7.0,
            num_directions: 8,
            stall_delta_mt: 1.2,
            stall_hold_ms: 500,
            min_travel_ms: 500,
            max_seek_ms: 4500,
            poll_interval_ms: 120,
            min_span_mt: 5.0,
        }
    }
}

/// Result of a host-driven 2-DOF compass envelope sweep.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HostCalib2DReport {
    pub node_id: u8,
    pub motor_a: u8,
    pub motor_b: u8,
    pub sensor_slot: u8,
    pub probe_voltage_v: f32,
    pub points: Vec<HostCalib2DPoint>,
    pub bbox_min_mt: Option<[f32; 3]>,
    pub bbox_max_mt: Option<[f32; 3]>,
    pub span_mt: Option<[f32; 3]>,
    pub max_axis_span_mt: Option<f32>,
    pub min_bus_voltage_v: Option<f32>,
    pub valid: bool,
    pub error: Option<String>,
}

/// Validate discovered 1-DOF endpoint angles and return `(lo, hi, span_rad, span_deg)`.
pub fn evaluate_1dof_span(
    ang_neg: f32,
    ang_pos: f32,
    min_span_deg: f32,
    max_span_deg: f32,
) -> Result<(f32, f32, f32, f32), String> {
    if !ang_neg.is_finite() || !ang_pos.is_finite() {
        return Err("Non-finite sensor angle encountered during sweep".to_string());
    }
    let lo = ang_neg.min(ang_pos);
    let hi = ang_neg.max(ang_pos);
    let span_rad = hi - lo;
    let span_deg = span_rad.to_degrees();
    if span_deg < min_span_deg {
        return Err(format!(
            "Measured span {span_deg:.1}° is below minimum {min_span_deg:.1}° (possible stall/friction)"
        ));
    }
    if span_deg > max_span_deg {
        return Err(format!(
            "Measured span {span_deg:.1}° exceeds maximum {max_span_deg:.1}° (possible wrap/glitch spike)"
        ));
    }
    Ok((lo, hi, span_rad, span_deg))
}

/// Generate evenly spaced `(dir_deg, volts_a, volts_b)` vectors around the compass.
pub fn compass_2dof_vectors(probe_voltage_v: f32, num_directions: usize) -> Vec<(f32, f32, f32)> {
    let n = num_directions.clamp(4, 36);
    let v = probe_voltage_v.abs();
    (0..n)
        .map(|i| {
            let deg = (i as f32) * (360.0 / n as f32);
            let rad = deg.to_radians();
            (deg, v * rad.cos(), v * rad.sin())
        })
        .collect()
}

/// Compute axis-aligned `[Bx, By, Bz]` bounding box and span from 2-DOF points.
pub fn evaluate_2dof_envelope(
    points: &[HostCalib2DPoint],
    min_span_mt: f32,
) -> Result<([f32; 3], [f32; 3], [f32; 3], f32), String> {
    if points.is_empty() {
        return Err("No valid 3D Hall samples collected".to_string());
    }
    let mut bmin = [f32::INFINITY; 3];
    let mut bmax = [f32::NEG_INFINITY; 3];
    for p in points {
        let xyz = [p.bx_mt, p.by_mt, p.bz_mt];
        for k in 0..3 {
            if xyz[k].is_finite() {
                bmin[k] = bmin[k].min(xyz[k]);
                bmax[k] = bmax[k].max(xyz[k]);
            }
        }
    }
    if bmin.iter().chain(bmax.iter()).any(|v| !v.is_finite()) {
        return Err("Invalid 3D Hall coordinates in envelope".to_string());
    }
    let span = [bmax[0] - bmin[0], bmax[1] - bmin[1], bmax[2] - bmin[2]];
    let max_axis = span[0].max(span[1]).max(span[2]);
    if max_axis < min_span_mt {
        return Err(format!(
            "Max magnetic span {max_axis:.2} mT is below minimum {min_span_mt:.2} mT"
        ));
    }
    Ok((bmin, bmax, span, max_axis))
}

fn read_f32_retry(session: &WorkbenchSession, nid: u8, addr: u16, min_v: f32, max_v: f32) -> Option<f32> {
    for _ in 0..3 {
        if let Ok(entry) = session.read_register(Some(nid), addr, 4) {
            if let Some(v) = entry.decoded_f32 {
                if v.is_finite() && (min_v..=max_v).contains(&v) {
                    return Some(v);
                }
            }
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    None
}

fn read_u8_retry(session: &WorkbenchSession, nid: u8, addr: u16) -> Option<u8> {
    for _ in 0..3 {
        if let Ok(entry) = session.read_register(Some(nid), addr, 1) {
            if let Some(v) = entry.decoded_u8 {
                return Some(v);
            }
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    None
}

fn read_mag_xyz(session: &WorkbenchSession, nid: u8, slot: u8) -> Option<[f32; 3]> {
    let base = registers::MB_MAG_SLOT0 + (slot as u16) * 0x10;
    let bx = read_f32_retry(session, nid, base, -200.0, 200.0)?;
    let by = read_f32_retry(session, nid, base + 4, -200.0, 200.0)?;
    let bz = read_f32_retry(session, nid, base + 8, -200.0, 200.0)?;
    Some([bx, by, bz])
}

fn write_reg(session: &WorkbenchSession, actor: &str, nid: u8, addr: u16, data: &[u8]) -> Result<(), String> {
    session.write_register(actor, Some(nid), addr, data.to_vec()).map(|_| ())
}

fn select_motor(session: &WorkbenchSession, actor: &str, nid: u8, slot: u8) -> bool {
    for _ in 0..5 {
        let _ = write_reg(session, actor, nid, registers::MB_MOTOR_SELECT, &[slot]);
        std::thread::sleep(Duration::from_millis(80));
        if read_u8_retry(session, nid, registers::MB_MOTOR_SELECT) == Some(slot) {
            // Allow firmware MultiBus snapshot to finish switching banks.
            std::thread::sleep(Duration::from_millis(120));
            return true;
        }
    }
    false
}

fn read_stable_angle_offset(
    session: &WorkbenchSession,
    nid: u8,
    raw_ref: f32,
) -> Option<f32> {
    // Wait until MB_ANGLE reflects a finite, self-consistent offset relative to MB_RAW_ANGLE.
    let mut prev_off: Option<f32> = None;
    for _ in 0..6 {
        if let Some(ang) = read_f32_retry(session, nid, registers::MB_ANGLE, -100.0, 100.0) {
            let off = ang - raw_ref;
            if let Some(p) = prev_off {
                if (off - p).abs() < 0.05 {
                    return Some(off);
                }
            }
            prev_off = Some(off);
        }
        std::thread::sleep(Duration::from_millis(80));
    }
    prev_off
}

fn disarm_motor(session: &WorkbenchSession, actor: &str, nid: u8, slot: u8) {
    let _ = write_reg(session, actor, nid, registers::MB_MOTOR_SELECT, &[slot]);
    let _ = write_reg(session, actor, nid, registers::MB_TARGET, &0.0f32.to_le_bytes());
    let _ = write_reg(session, actor, nid, registers::MB_ENABLE, &[0]);
}

/// Run host-driven voltage + angle-sensor 1-DOF endpoint calibration.
pub fn run_host_calib_1dof(
    session: &WorkbenchSession,
    actor: &str,
    cfg: &HostCalib1DConfig,
) -> HostCalib1DReport {
    let nid = cfg.node_id.unwrap_or_else(|| session.active_node_id());
    let slot = cfg.motor_slot.min(3);
    let volts = cfg.probe_voltage_v.abs().clamp(0.5, 24.0);
    let poll = Duration::from_millis(cfg.poll_interval_ms.clamp(40, 500));
    let min_travel = Duration::from_millis(cfg.min_travel_ms.max(800));
    let stall_hold = Duration::from_millis(cfg.stall_hold_ms.max(600));
    let max_seek = Duration::from_millis(cfg.max_seek_ms.max(1500));

    select_motor(session, actor, nid, slot);
    // Save existing soft limits and temporarily widen to [-100, +100] rad so stale
    // limits cannot clamp either direction during calibration.
    let saved_min = read_f32_retry(session, nid, registers::MB_MIN_POSITION_LIMIT, -1000.0, 1000.0);
    let saved_max = read_f32_retry(session, nid, registers::MB_MAX_POSITION_LIMIT, -1000.0, 1000.0);
    let _ = write_reg(session, actor, nid, registers::MB_MIN_POSITION_LIMIT, &(-100.0f32).to_le_bytes());
    let _ = write_reg(session, actor, nid, registers::MB_MAX_POSITION_LIMIT, &(100.0f32).to_le_bytes());
    let _ = write_reg(session, actor, nid, registers::MB_VOLTAGE_LIMIT, &volts.to_le_bytes());
    let _ = write_reg(session, actor, nid, registers::MB_CONTROL_MODE, &[0]);
    let base_raw = read_f32_retry(session, nid, registers::MB_RAW_ANGLE, -100.0, 100.0);
    let zero_off = base_raw
        .and_then(|r| read_stable_angle_offset(session, nid, r))
        .unwrap_or(0.0);

    let mut min_vbus: Option<f32> = None;

    let mut seek_once = |dir_v: f32, travel_floor: Duration, hold_floor: Duration| -> (Option<f32>, usize) {
        select_motor(session, actor, nid, slot);
        for _ in 0..4 {
            let _ = write_reg(session, actor, nid, registers::MB_CONTROL_MODE, &[0]);
            let _ = write_reg(session, actor, nid, registers::MB_VOLTAGE_LIMIT, &volts.to_le_bytes());
            let _ = write_reg(session, actor, nid, registers::MB_ENABLE, &[1]);
            let _ = write_reg(session, actor, nid, registers::MB_TARGET, &dir_v.to_le_bytes());
            if read_u8_retry(session, nid, registers::MB_ENABLE) == Some(1) {
                break;
            }
            std::thread::sleep(Duration::from_millis(40));
        }

        let t0 = Instant::now();
        let mut ref_raw: Option<f32> = None;
        let mut ref_at = t0;
        let mut last_raw: Option<f32> = None;
        let mut samples = 0usize;

        while t0.elapsed() < max_seek {
            std::thread::sleep(poll);
            if let Some(vb) = read_f32_retry(session, nid, registers::MB_PRESENT_BUS_VOLTAGE, 0.5, 60.0) {
                min_vbus = Some(min_vbus.map_or(vb, |prev| prev.min(vb)));
            }
            if let Some(r) = read_f32_retry(session, nid, registers::MB_RAW_ANGLE, -100.0, 100.0) {
                samples += 1;
                last_raw = Some(r);
                let now = Instant::now();
                match ref_raw {
                    None => {
                        ref_raw = Some(r);
                        ref_at = now;
                    }
                    Some(prev) if (r - prev).abs() >= cfg.stall_delta_rad => {
                        ref_raw = Some(r);
                        ref_at = now;
                    }
                    Some(_) => {
                        if t0.elapsed() >= travel_floor && now.duration_since(ref_at) >= hold_floor {
                            break;
                        }
                    }
                }
            }
        }
        (last_raw, samples)
    };

    // Double-touch seek: hit endstop, briefly retract in opposite direction to clear
    // stiction/gear binding, then re-touch to confirm the endpoint.
    let retract = Duration::from_millis(cfg.retract_ms.min(1000));
    let mut seek = |dir_v: f32| -> (Option<f32>, Option<f32>, usize) {
        let (_first_raw, n1) = seek_once(dir_v, min_travel, stall_hold);
        let (final_raw, n2) = if !retract.is_zero() {
            let _ = write_reg(session, actor, nid, registers::MB_TARGET, &(-dir_v).to_le_bytes());
            std::thread::sleep(retract);
            seek_once(dir_v, Duration::from_millis(400), Duration::from_millis(400))
        } else {
            (_first_raw, 0)
        };
        disarm_motor(session, actor, nid, slot);
        std::thread::sleep(Duration::from_millis(200));
        let last_ang = final_raw.map(|r| r + zero_off);
        (final_raw, last_ang, n1 + n2)
    };

    let (raw_neg, ang_neg, samples_neg) = seek(-volts);
    let (raw_pos, ang_pos, samples_pos) = seek(volts);
    disarm_motor(session, actor, nid, slot);
    let _ = write_reg(session, actor, nid, registers::MB_ENABLE_ALL, &[0]);

    let mut report = HostCalib1DReport {
        node_id: nid,
        motor_slot: slot,
        probe_voltage_v: volts,
        min_angle_rad: None,
        max_angle_rad: None,
        neg_raw_rad: raw_neg,
        pos_raw_rad: raw_pos,
        span_rad: None,
        span_deg: None,
        min_bus_voltage_v: min_vbus,
        samples_neg,
        samples_pos,
        limits_applied: false,
        nvm_saved: false,
        valid: false,
        error: None,
    };

    match (ang_neg, ang_pos) {
        (Some(an), Some(ap)) => match evaluate_1dof_span(an, ap, cfg.min_span_deg, cfg.max_span_deg) {
            Ok((lo, hi, sr, sd)) => {
                report.min_angle_rad = Some(lo);
                report.max_angle_rad = Some(hi);
                report.span_rad = Some(sr);
                report.span_deg = Some(sd);
                report.valid = true;
                if cfg.apply_limits {
                    select_motor(session, actor, nid, slot);
                    let w1 = write_reg(session, actor, nid, registers::MB_MIN_POSITION_LIMIT, &lo.to_le_bytes()).is_ok();
                    let w2 = write_reg(session, actor, nid, registers::MB_MAX_POSITION_LIMIT, &hi.to_le_bytes()).is_ok();
                    report.limits_applied = w1 && w2;
                }
                if cfg.save_nvm && report.limits_applied {
                    report.nvm_saved = write_reg(session, actor, nid, registers::MB_SAVE_CONFIG, &[0x55]).is_ok();
                }
            }
            Err(err) => {
                // Restore previous soft limits on failed sweep.
                select_motor(session, actor, nid, slot);
                if let Some(mn) = saved_min {
                    let _ = write_reg(session, actor, nid, registers::MB_MIN_POSITION_LIMIT, &mn.to_le_bytes());
                }
                if let Some(mx) = saved_max {
                    let _ = write_reg(session, actor, nid, registers::MB_MAX_POSITION_LIMIT, &mx.to_le_bytes());
                }
                report.error = Some(err);
            }
        },
        _ => {
            select_motor(session, actor, nid, slot);
            if let Some(mn) = saved_min {
                let _ = write_reg(session, actor, nid, registers::MB_MIN_POSITION_LIMIT, &mn.to_le_bytes());
            }
            if let Some(mx) = saved_max {
                let _ = write_reg(session, actor, nid, registers::MB_MAX_POSITION_LIMIT, &mx.to_le_bytes());
            }
            report.error = Some("Failed to read valid endpoint angles on both directions".to_string());
        }
    }
    report
}

/// Run host-driven voltage + 3D Hall 2-DOF compass envelope sweep.
///
/// Temporarily clears `MB_COUPLING_MASK` to drive `(motor_a, motor_b)` directly
/// in voltage mode, and always disarms both motors + restores `MB_COUPLING_MASK`
/// on exit.
pub fn run_host_calib_2dof(
    session: &WorkbenchSession,
    actor: &str,
    cfg: &HostCalib2DConfig,
) -> HostCalib2DReport {
    let nid = cfg.node_id.unwrap_or_else(|| session.active_node_id());
    let ma = cfg.motor_a.min(3);
    let mb = cfg.motor_b.min(3);
    let slot = cfg.sensor_slot.min(3);
    let volts = cfg.probe_voltage_v.abs().clamp(0.5, 24.0);
    let poll = Duration::from_millis(cfg.poll_interval_ms.clamp(40, 500));
    let min_travel = Duration::from_millis(cfg.min_travel_ms);
    let stall_hold = Duration::from_millis(cfg.stall_hold_ms);
    let max_seek = Duration::from_millis(cfg.max_seek_ms.max(1000));

    let saved_coupling = read_u8_retry(session, nid, registers::MB_COUPLING_MASK).unwrap_or(0);
    let _ = write_reg(session, actor, nid, registers::MB_ENABLE_ALL, &[0]);
    let _ = write_reg(session, actor, nid, registers::MB_CALIB_COMMAND, &[0]);
    let _ = write_reg(session, actor, nid, registers::MB_COUPLING_MASK, &[0]);

    for m in [ma, mb] {
        select_motor(session, actor, nid, m);
        let _ = write_reg(session, actor, nid, registers::MB_VOLTAGE_LIMIT, &volts.to_le_bytes());
        let _ = write_reg(session, actor, nid, registers::MB_CONTROL_MODE, &[0]);
        let _ = write_reg(session, actor, nid, registers::MB_TARGET, &0.0f32.to_le_bytes());
    }

    let mut min_vbus: Option<f32> = None;
    let mut points = Vec::new();

    for (deg, va, vb) in compass_2dof_vectors(volts, cfg.num_directions) {
        select_motor(session, actor, nid, ma);
        let _ = write_reg(session, actor, nid, registers::MB_ENABLE, &[1]);
        let _ = write_reg(session, actor, nid, registers::MB_TARGET, &va.to_le_bytes());

        select_motor(session, actor, nid, mb);
        let _ = write_reg(session, actor, nid, registers::MB_ENABLE, &[1]);
        let _ = write_reg(session, actor, nid, registers::MB_TARGET, &vb.to_le_bytes());

        let t0 = Instant::now();
        let mut ref_xyz: Option<[f32; 3]> = None;
        let mut ref_at = t0;
        let mut last_xyz: Option<[f32; 3]> = None;

        while t0.elapsed() < max_seek {
            std::thread::sleep(poll);
            if let Some(bus_v) = read_f32_retry(session, nid, registers::MB_PRESENT_BUS_VOLTAGE, 0.5, 60.0) {
                min_vbus = Some(min_vbus.map_or(bus_v, |prev| prev.min(bus_v)));
            }
            if let Some(xyz) = read_mag_xyz(session, nid, slot) {
                last_xyz = Some(xyz);
                let now = Instant::now();
                match ref_xyz {
                    None => {
                        ref_xyz = Some(xyz);
                        ref_at = now;
                    }
                    Some(prev) => {
                        let d = ((xyz[0] - prev[0]).powi(2)
                            + (xyz[1] - prev[1]).powi(2)
                            + (xyz[2] - prev[2]).powi(2))
                        .sqrt();
                        if d >= cfg.stall_delta_mt {
                            ref_xyz = Some(xyz);
                            ref_at = now;
                        } else if t0.elapsed() >= min_travel && now.duration_since(ref_at) >= stall_hold {
                            break;
                        }
                    }
                }
            }
        }

        if let Some([bx, by, bz]) = last_xyz {
            points.push(HostCalib2DPoint {
                dir_deg: deg,
                volts_a: va,
                volts_b: vb,
                bx_mt: bx,
                by_mt: by,
                bz_mt: bz,
                norm_mt: (bx * bx + by * by + bz * bz).sqrt(),
            });
        }
    }

    // Always disarm both motors and restore the original coupling mask.
    disarm_motor(session, actor, nid, ma);
    disarm_motor(session, actor, nid, mb);
    let _ = write_reg(session, actor, nid, registers::MB_ENABLE_ALL, &[0]);
    let _ = write_reg(session, actor, nid, registers::MB_COUPLING_MASK, &[saved_coupling]);

    let mut report = HostCalib2DReport {
        node_id: nid,
        motor_a: ma,
        motor_b: mb,
        sensor_slot: slot,
        probe_voltage_v: volts,
        points,
        bbox_min_mt: None,
        bbox_max_mt: None,
        span_mt: None,
        max_axis_span_mt: None,
        min_bus_voltage_v: min_vbus,
        valid: false,
        error: None,
    };

    match evaluate_2dof_envelope(&report.points, cfg.min_span_mt) {
        Ok((bmin, bmax, span, max_axis)) => {
            report.bbox_min_mt = Some(bmin);
            report.bbox_max_mt = Some(bmax);
            report.span_mt = Some(span);
            report.max_axis_span_mt = Some(max_axis);
            report.valid = true;
        }
        Err(err) => {
            report.error = Some(err);
        }
    }
    report
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_evaluate_1dof_span_validation() {
        let ok = evaluate_1dof_span(-1.66, 0.65, 15.0, 360.0).unwrap();
        assert!((ok.0 - (-1.66)).abs() < 1e-5);
        assert!((ok.1 - 0.65).abs() < 1e-5);
        assert!(ok.3 > 130.0 && ok.3 < 135.0);

        // Degenerate stall rejected.
        assert!(evaluate_1dof_span(-0.825, -0.824, 15.0, 360.0).is_err());

        // Glitch/multi-turn spike (e.g. 2808.9 deg) rejected.
        assert!(evaluate_1dof_span(-5.67, 43.36, 15.0, 360.0).is_err());

        // Reversed polarity handled identically.
        let rev = evaluate_1dof_span(0.65, -1.66, 15.0, 360.0).unwrap();
        assert_eq!(rev.0, ok.0);
        assert_eq!(rev.1, ok.1);
    }

    #[test]
    fn test_compass_2dof_vectors_and_envelope() {
        let vecs = compass_2dof_vectors(7.0, 8);
        assert_eq!(vecs.len(), 8);
        assert!((vecs[0].1 - 7.0).abs() < 1e-4 && vecs[0].2.abs() < 1e-4);
        assert!(vecs[2].1.abs() < 1e-4 && (vecs[2].2 - 7.0).abs() < 1e-4);

        let pts = vec![
            HostCalib2DPoint { dir_deg: 0.0, volts_a: 7.0, volts_b: 0.0, bx_mt: -30.0, by_mt: -10.0, bz_mt: 20.0, norm_mt: 37.4 },
            HostCalib2DPoint { dir_deg: 180.0, volts_a: -7.0, volts_b: 0.0, bx_mt: 25.0, by_mt: 22.0, bz_mt: 80.0, norm_mt: 86.7 },
        ];
        let (bmin, bmax, span, max_axis) = evaluate_2dof_envelope(&pts, 5.0).unwrap();
        assert_eq!(bmin, [-30.0, -10.0, 20.0]);
        assert_eq!(bmax, [25.0, 22.0, 80.0]);
        assert_eq!(span, [55.0, 32.0, 60.0]);
        assert_eq!(max_axis, 60.0);

        assert!(evaluate_2dof_envelope(&pts[..1], 5.0).is_err());
    }
}
