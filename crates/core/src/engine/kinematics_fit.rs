//! Host-side `f64` nonlinear kinematic model fitting for `bareConfig`.
//!
//! Fits measured `(theta_mot, theta_out)` samples (1-DOF) or `(m0, m1) -> (o0, o1)`
//! pairs (2-DOF) on the host or WASM frontend so MCU Flash stays lean.
//!
//! Candidate models:
//! - [`KinematicModel::LinearGear`]: closed-form ordinary least squares.
//! - [`KinematicModel::EccentricCam`]: Levenberg-Marquardt `f64` fit.
//! - [`KinematicModel::FourBarLinkage`]: multi-start Levenberg-Marquardt over
//!   Freudenstein's equation.
//! - [`KinematicModel::CoupledDifferential`]: 2D linear least squares (`2x2` matrix).
//! - [`KinematicModel::LutTransmission`]: piecewise-linear resampling fallback when
//!   best analytical RMSE exceeds the configured threshold (default `1.5°`).

use serde::{Deserialize, Serialize};

/// Default knot count for piecewise-linear LUT fallback.
pub const DEFAULT_LUT_POINTS: usize = 32;

/// Default RMSE threshold (degrees) above which `LutTransmission` is promoted as best.
pub const DEFAULT_LUT_FALLBACK_THRESHOLD_DEG: f64 = 1.5;

/// Fitted kinematic transmission model.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum KinematicModel {
    LinearGear {
        ratio: f64,
        offset: f64,
    },
    EccentricCam {
        radius: f64,
        eccentricity: f64,
        phase: f64,
        offset: f64,
    },
    FourBarLinkage {
        l1: f64,
        l2: f64,
        l3: f64,
        l4: f64,
        phase: f64,
        out_offset: f64,
        branch: i8,
    },
    CoupledDifferential {
        matrix: [[f64; 2]; 2],
        offsets: [f64; 2],
    },
    LutTransmission {
        x_min: f64,
        x_max: f64,
        table: Vec<f64>,
    },
}

impl KinematicModel {
    /// Short human-readable model name.
    pub fn name(&self) -> &'static str {
        match self {
            Self::LinearGear { .. } => "LinearGear",
            Self::EccentricCam { .. } => "EccentricCam",
            Self::FourBarLinkage { .. } => "FourBarLinkage",
            Self::CoupledDifferential { .. } => "CoupledDifferential",
            Self::LutTransmission { .. } => "LutTransmission",
        }
    }

    /// Evaluate a 1-DOF model at motor angle `theta_mot` (radians).
    pub fn eval_1d(&self, theta_mot: f64) -> f64 {
        match self {
            Self::LinearGear { ratio, offset } => ratio * theta_mot + offset,
            Self::EccentricCam {
                radius,
                eccentricity,
                phase,
                offset,
            } => {
                let a = theta_mot + phase;
                offset + (eccentricity * a.sin()).atan2(radius + eccentricity * a.cos())
            }
            Self::FourBarLinkage {
                l1,
                l2,
                l3,
                l4,
                phase,
                out_offset,
                branch,
            } => eval_four_bar(*l1, *l2, *l3, *l4, theta_mot + phase, *branch)
                .map(|y| y + out_offset)
                .unwrap_or(f64::NAN),
            Self::LutTransmission { x_min, x_max, table } => {
                eval_lut(*x_min, *x_max, table, theta_mot)
            }
            Self::CoupledDifferential { matrix, offsets } => {
                matrix[0][0] * theta_mot + offsets[0]
            }
        }
    }

    /// Evaluate a 2-DOF differential coupling model.
    pub fn eval_2d(&self, m0: f64, m1: f64) -> (f64, f64) {
        match self {
            Self::CoupledDifferential { matrix, offsets } => (
                matrix[0][0] * m0 + matrix[0][1] * m1 + offsets[0],
                matrix[1][0] * m0 + matrix[1][1] * m1 + offsets[1],
            ),
            _ => (self.eval_1d(m0), self.eval_1d(m1)),
        }
    }

    /// Convert to compact `ControlTable` / `ApplyJointKinematics` parameters:
    /// `(coupling_mask, gear_ratio, diff_matrix, linkage_lengths)`.
    pub fn to_control_table_params(&self) -> (u8, f32, [f32; 4], [f32; 4]) {
        match self {
            Self::LinearGear { ratio, .. } => (0, *ratio as f32, [1.0, 0.0, 0.0, 1.0], [0.0; 4]),
            Self::EccentricCam {
                radius,
                eccentricity,
                phase,
                offset,
            } => (
                0,
                1.0,
                [1.0, 0.0, 0.0, 1.0],
                [
                    *radius as f32,
                    *eccentricity as f32,
                    *phase as f32,
                    *offset as f32,
                ],
            ),
            Self::FourBarLinkage { l1, l2, l3, l4, .. } => (
                0,
                1.0,
                [1.0, 0.0, 0.0, 1.0],
                [*l1 as f32, *l2 as f32, *l3 as f32, *l4 as f32],
            ),
            Self::CoupledDifferential { matrix, .. } => (
                1,
                1.0,
                [
                    matrix[0][0] as f32,
                    matrix[0][1] as f32,
                    matrix[1][0] as f32,
                    matrix[1][1] as f32,
                ],
                [0.0; 4],
            ),
            Self::LutTransmission { x_min, x_max, table } => (
                0,
                1.0,
                [1.0, 0.0, 0.0, 1.0],
                [*x_min as f32, *x_max as f32, table.len() as f32, 0.0],
            ),
        }
    }

    /// Format a runtime INI snippet suitable for `{board_name}-{profile_name}.cfg`.
    pub fn format_ini_section(&self) -> String {
        match self {
            Self::LinearGear { ratio, offset } => format!(
                "[kinematics.fitted]\nmodel = linear_gear\nratio = {ratio:.6}\noffset = {offset:.6}\n"
            ),
            Self::EccentricCam {
                radius,
                eccentricity,
                phase,
                offset,
            } => format!(
                "[kinematics.fitted]\nmodel = eccentric_cam\nradius = {radius:.6}\neccentricity = {eccentricity:.6}\nphase = {phase:.6}\noffset = {offset:.6}\n"
            ),
            Self::FourBarLinkage {
                l1,
                l2,
                l3,
                l4,
                phase,
                out_offset,
                branch,
            } => format!(
                "[kinematics.fitted]\nmodel = four_bar_linkage\nl1 = {l1:.6}\nl2 = {l2:.6}\nl3 = {l3:.6}\nl4 = {l4:.6}\nphase = {phase:.6}\nout_offset = {out_offset:.6}\nbranch = {branch}\n"
            ),
            Self::CoupledDifferential { matrix, offsets } => format!(
                "[kinematics.fitted]\nmodel = coupled_differential\nm00 = {:.6}\nm01 = {:.6}\nm10 = {:.6}\nm11 = {:.6}\noffset0 = {:.6}\noffset1 = {:.6}\n",
                matrix[0][0], matrix[0][1], matrix[1][0], matrix[1][1], offsets[0], offsets[1]
            ),
            Self::LutTransmission { x_min, x_max, table } => {
                let vals = table
                    .iter()
                    .map(|v| format!("{v:.5}"))
                    .collect::<Vec<_>>()
                    .join(", ");
                format!(
                    "[kinematics.fitted]\nmodel = lut_transmission\nx_min = {x_min:.6}\nx_max = {x_max:.6}\ncount = {}\ntable = [{vals}]\n",
                    table.len()
                )
            }
        }
    }
}

/// One ranked candidate model with fit quality metrics.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FitCandidate {
    pub name: String,
    pub model: KinematicModel,
    pub rmse_rad: f64,
    pub rmse_deg: f64,
    pub r_squared: f64,
    pub predicted_rad: Vec<f64>,
}

/// Full ranking report produced by [`fit_kinematics_1d`] or [`fit_coupled_differential`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct KinematicFitReport {
    pub sample_count: usize,
    pub candidates: Vec<FitCandidate>,
    pub best_index: usize,
    pub used_lut_fallback: bool,
    pub lut_fallback_threshold_deg: f64,
}

impl KinematicFitReport {
    /// Returns the winning candidate model.
    pub fn best(&self) -> Option<&FitCandidate> {
        self.candidates.get(self.best_index)
    }
}

/// Fit all 1-DOF candidate models (`LinearGear`, `EccentricCam`, `FourBarLinkage`,
/// and `LutTransmission<32>` fallback) and rank them by RMSE.
pub fn fit_kinematics_1d(samples: &[(f64, f64)]) -> Result<KinematicFitReport, String> {
    fit_kinematics_1d_with_options(
        samples,
        DEFAULT_LUT_POINTS,
        DEFAULT_LUT_FALLBACK_THRESHOLD_DEG,
    )
}

/// Fit 1-DOF candidate models with configurable LUT knot count and fallback RMSE threshold.
pub fn fit_kinematics_1d_with_options(
    samples: &[(f64, f64)],
    lut_points: usize,
    lut_fallback_threshold_deg: f64,
) -> Result<KinematicFitReport, String> {
    if samples.len() < 4 {
        return Err("At least 4 (theta_mot, theta_out) samples are required".to_string());
    }
    let finite: Vec<(f64, f64)> = samples
        .iter()
        .copied()
        .filter(|(x, y)| x.is_finite() && y.is_finite())
        .collect();
    if finite.len() < 4 {
        return Err("At least 4 finite samples are required".to_string());
    }

    let mut analytical: Vec<FitCandidate> = Vec::new();
    analytical.push(fit_linear_gear(&finite));
    if let Some(cam) = fit_eccentric_cam(&finite) {
        analytical.push(cam);
    }
    if let Some(fb) = fit_four_bar_linkage(&finite) {
        analytical.push(fb);
    }

    analytical.sort_by(|a, b| a.rmse_rad.partial_cmp(&b.rmse_rad).unwrap_or(std::cmp::Ordering::Equal));

    let best_analytical_deg = analytical
        .first()
        .map(|c| c.rmse_deg)
        .unwrap_or(f64::INFINITY);

    let lut = fit_lut_transmission(&finite, lut_points.max(4));
    let used_lut_fallback = best_analytical_deg > lut_fallback_threshold_deg && lut.rmse_deg < best_analytical_deg;

    let mut candidates = analytical;
    if used_lut_fallback {
        candidates.insert(0, lut);
    } else {
        candidates.push(lut);
    }

    Ok(KinematicFitReport {
        sample_count: finite.len(),
        candidates,
        best_index: 0,
        used_lut_fallback,
        lut_fallback_threshold_deg,
    })
}

/// Closed-form ordinary least squares fit for `theta_out = ratio * theta_mot + offset`.
pub fn fit_linear_gear(samples: &[(f64, f64)]) -> FitCandidate {
    let n = samples.len() as f64;
    let mx = samples.iter().map(|(x, _)| x).sum::<f64>() / n;
    let my = samples.iter().map(|(_, y)| y).sum::<f64>() / n;
    let num: f64 = samples.iter().map(|(x, y)| (x - mx) * (y - my)).sum();
    let den: f64 = samples.iter().map(|(x, _)| (x - mx) * (x - mx)).sum();
    let ratio = if den.abs() > 1e-12 { num / den } else { 0.0 };
    let offset = my - ratio * mx;
    let model = KinematicModel::LinearGear { ratio, offset };
    score_1d(samples, model)
}

/// Multi-start Levenberg-Marquardt fit for an eccentric cam follower:
/// `theta_out = offset + atan2(e * sin(theta_mot + phase), r + e * cos(theta_mot + phase))`.
pub fn fit_eccentric_cam(samples: &[(f64, f64)]) -> Option<FitCandidate> {
    if samples.len() < 4 {
        return None;
    }
    let y_mean = samples.iter().map(|(_, y)| *y).sum::<f64>() / samples.len() as f64;
    let y_amp = samples
        .iter()
        .map(|(_, y)| (y - y_mean).abs())
        .fold(0.0f64, f64::max)
        .clamp(0.05, 1.4);
    let e_init = y_amp.sin().clamp(0.05, 0.85);

    let mut best_params = [1.0, e_init, 0.0, y_mean];
    let mut best_cost = f64::INFINITY;

    for phase_seed in [0.0, 1.57, -1.57, std::f64::consts::PI] {
        let mut p = [1.0, e_init, phase_seed, y_mean];
        let cost = lm_optimize(
            &mut p,
            40,
            |params, out| {
                let r = params[0].abs().max(0.1);
                let e = params[1].clamp(0.0, r * 0.98);
                let ph = params[2];
                let off = params[3];
                out.clear();
                for &(x, y) in samples {
                    let a = x + ph;
                    let pred = off + (e * a.sin()).atan2(r + e * a.cos());
                    out.push(pred - y);
                }
            },
            |params| {
                params[0] = params[0].abs().clamp(0.1, 10.0);
                params[1] = params[1].clamp(0.0, params[0] * 0.98);
            },
        );
        if cost.is_finite() && cost < best_cost {
            best_cost = cost;
            best_params = p;
        }
    }

    if !best_cost.is_finite() {
        return None;
    }
    let model = KinematicModel::EccentricCam {
        radius: best_params[0],
        eccentricity: best_params[1],
        phase: best_params[2],
        offset: best_params[3],
    };
    Some(score_1d(samples, model))
}

/// Multi-start Levenberg-Marquardt fit for a planar 4-bar linkage using Freudenstein's equation.
pub fn fit_four_bar_linkage(samples: &[(f64, f64)]) -> Option<FitCandidate> {
    if samples.len() < 6 {
        return None;
    }
    let y_mean = samples.iter().map(|(_, y)| *y).sum::<f64>() / samples.len() as f64;
    let y_span = {
        let ymin = samples.iter().map(|(_, y)| *y).fold(f64::INFINITY, f64::min);
        let ymax = samples.iter().map(|(_, y)| *y).fold(f64::NEG_INFINITY, f64::max);
        (ymax - ymin).max(0.2)
    };

    // Seed several common crank-rocker proportions across both assembly branches.
    let seeds: &[(f64, f64, f64, f64, f64)] = &[
        (1.0, 0.35, 1.0, 0.6, 0.0),
        (1.0, 0.45, 0.95, 0.7, 0.5),
        (1.0, (y_span * 0.25).clamp(0.15, 0.65), 1.05, 0.55, -0.5),
        (1.0, 0.5, 1.1, 0.8, 1.57),
    ];

    let mut best_model: Option<KinematicModel> = None;
    let mut best_cost = f64::INFINITY;

    for &branch in &[1i8, -1i8] {
        for &(l1, l2, l3, l4, phase) in seeds {
            // Normalize l1 = 1.0 to eliminate overall scale ambiguity; optimize [l2, l3, l4, phase, out_offset].
            let mut p = [l2, l3, l4, phase, y_mean - 1.2 * (branch as f64)];
            let cost = lm_optimize(
                &mut p,
                35,
                |params, out| {
                    out.clear();
                    for &(x, y) in samples {
                        match eval_four_bar(l1, params[0], params[1], params[2], x + params[3], branch) {
                            Some(theta_out) if theta_out.is_finite() => {
                                let err = wrap_angle(theta_out + params[4] - y);
                                out.push(err);
                            }
                            _ => out.push(2.0), // smooth penalty for unreachable crank pose
                        }
                    }
                },
                |params| {
                    params[0] = params[0].clamp(0.08, 4.0);
                    params[1] = params[1].clamp(0.15, 5.0);
                    params[2] = params[2].clamp(0.15, 5.0);
                },
            );

            if cost.is_finite() && cost < best_cost {
                best_cost = cost;
                best_model = Some(KinematicModel::FourBarLinkage {
                    l1,
                    l2: p[0],
                    l3: p[1],
                    l4: p[2],
                    phase: p[3],
                    out_offset: p[4],
                    branch,
                });
            }
        }
    }

    let model = best_model?;
    let mut cand = score_1d(samples, model);
    if !cand.rmse_rad.is_finite() {
        return None;
    }
    // Keep wrapped RMSE consistent with optimization objective.
    let mut sum_sq = 0.0;
    for (&(_, y), p) in samples.iter().zip(cand.predicted_rad.iter_mut()) {
        if p.is_finite() {
            let err = wrap_angle(*p - y);
            *p = y + err;
            sum_sq += err * err;
        } else {
            sum_sq += 4.0;
        }
    }
    let rmse_rad = (sum_sq / samples.len() as f64).sqrt();
    cand.rmse_rad = rmse_rad;
    cand.rmse_deg = rmse_rad.to_degrees();
    Some(cand)
}

/// 2D ordinary least-squares fit for a coupled differential pair:
/// `o0 = m00*m0 + m01*m1 + o0_off`, `o1 = m10*m0 + m11*m1 + o1_off`.
pub fn fit_coupled_differential(
    motor_pairs: &[(f64, f64)],
    out_pairs: &[(f64, f64)],
) -> Result<FitCandidate, String> {
    if motor_pairs.len() != out_pairs.len() || motor_pairs.len() < 3 {
        return Err("Need matching motor_pairs and out_pairs with at least 3 samples".to_string());
    }
    let row0 = solve_linear_2d(motor_pairs, out_pairs.iter().map(|(y, _)| *y))?;
    let row1 = solve_linear_2d(motor_pairs, out_pairs.iter().map(|(_, y)| *y))?;
    let model = KinematicModel::CoupledDifferential {
        matrix: [[row0[0], row0[1]], [row1[0], row1[1]]],
        offsets: [row0[2], row1[2]],
    };

    let mut sum_sq = 0.0;
    let mut y_vals = Vec::with_capacity(out_pairs.len() * 2);
    let mut predicted_rad = Vec::with_capacity(out_pairs.len());
    for (&(m0, m1), &(y0, y1)) in motor_pairs.iter().zip(out_pairs.iter()) {
        let (p0, p1) = model.eval_2d(m0, m1);
        sum_sq += (p0 - y0).powi(2) + (p1 - y1).powi(2);
        y_vals.push(y0);
        y_vals.push(y1);
        predicted_rad.push(p0);
    }
    let rmse_rad = (sum_sq / (out_pairs.len() * 2) as f64).sqrt();
    let mean_y = y_vals.iter().sum::<f64>() / y_vals.len() as f64;
    let ss_tot: f64 = y_vals.iter().map(|y| (y - mean_y).powi(2)).sum();
    let r_squared = if ss_tot > 1e-12 {
        1.0 - (sum_sq / ss_tot)
    } else {
        1.0
    };

    Ok(FitCandidate {
        name: model.name().to_string(),
        model,
        rmse_rad,
        rmse_deg: rmse_rad.to_degrees(),
        r_squared,
        predicted_rad,
    })
}

/// Resample samples into a piecewise-linear lookup table (`LutTransmission`).
pub fn fit_lut_transmission(samples: &[(f64, f64)], num_points: usize) -> FitCandidate {
    let n = num_points.max(2);
    let x_min = samples.iter().map(|(x, _)| *x).fold(f64::INFINITY, f64::min);
    let x_max = samples.iter().map(|(x, _)| *x).fold(f64::NEG_INFINITY, f64::max);
    let span = (x_max - x_min).max(1e-9);

    let mut sums = vec![0.0f64; n];
    let mut weights = vec![0.0f64; n];
    for &(x, y) in samples {
        let u = ((x - x_min) / span).clamp(0.0, 1.0) * (n - 1) as f64;
        let lo = u.floor() as usize;
        let hi = (lo + 1).min(n - 1);
        let t = u - lo as f64;
        sums[lo] += y * (1.0 - t);
        weights[lo] += 1.0 - t;
        sums[hi] += y * t;
        weights[hi] += t;
    }

    let mut table = vec![f64::NAN; n];
    for i in 0..n {
        if weights[i] > 1e-9 {
            table[i] = sums[i] / weights[i];
        }
    }

    // Fill any empty bins by linear interpolation from neighboring populated knots.
    let mut last_valid: Option<usize> = None;
    for i in 0..n {
        if table[i].is_finite() {
            if let Some(prev) = last_valid {
                if i - prev > 1 {
                    let y0 = table[prev];
                    let y1 = table[i];
                    for k in (prev + 1)..i {
                        let frac = (k - prev) as f64 / (i - prev) as f64;
                        table[k] = y0 + frac * (y1 - y0);
                    }
                }
            } else {
                for k in 0..i {
                    table[k] = table[i];
                }
            }
            last_valid = Some(i);
        }
    }
    if let Some(last) = last_valid {
        for k in (last + 1)..n {
            table[k] = table[last];
        }
    } else {
        table.fill(0.0);
    }

    let model = KinematicModel::LutTransmission { x_min, x_max, table };
    score_1d(samples, model)
}

/// Evaluate Freudenstein's equation for a planar 4-bar linkage at crank angle `alpha`.
pub fn eval_four_bar(l1: f64, l2: f64, l3: f64, l4: f64, alpha: f64, branch: i8) -> Option<f64> {
    if l1 <= 1e-6 || l2 <= 1e-6 || l3 <= 1e-6 || l4 <= 1e-6 {
        return None;
    }
    let k1 = l1 / l2;
    let k2 = l1 / l4;
    let k3 = (l2 * l2 - l3 * l3 + l4 * l4 + l1 * l1) / (2.0 * l2 * l4);
    let ca = alpha.cos();
    let sa = alpha.sin();
    let a = ca - k1 - k2 * ca + k3;
    let b = -2.0 * sa;
    let c = k1 - (k2 + 1.0) * ca + k3;
    let disc = b * b - 4.0 * a * c;
    if disc < 0.0 || a.abs() < 1e-12 {
        return None;
    }
    let sign = if branch >= 0 { 1.0 } else { -1.0 };
    let t = (-b + sign * disc.sqrt()) / (2.0 * a);
    Some(2.0 * t.atan())
}

fn eval_lut(x_min: f64, x_max: f64, table: &[f64], x: f64) -> f64 {
    if table.is_empty() {
        return 0.0;
    }
    if table.len() == 1 {
        return table[0];
    }
    let span = (x_max - x_min).max(1e-9);
    let u = ((x - x_min) / span).clamp(0.0, 1.0) * (table.len() - 1) as f64;
    let lo = u.floor() as usize;
    let hi = (lo + 1).min(table.len() - 1);
    let t = u - lo as f64;
    table[lo] * (1.0 - t) + table[hi] * t
}

fn score_1d(samples: &[(f64, f64)], model: KinematicModel) -> FitCandidate {
    let mut predicted_rad = Vec::with_capacity(samples.len());
    let mut ss_res = 0.0;
    let mean_y = samples.iter().map(|(_, y)| *y).sum::<f64>() / samples.len() as f64;
    let mut ss_tot = 0.0;
    let mut invalid = false;

    for &(x, y) in samples {
        let p = model.eval_1d(x);
        predicted_rad.push(p);
        if p.is_finite() {
            let err = p - y;
            ss_res += err * err;
        } else {
            invalid = true;
            ss_res += 100.0;
        }
        ss_tot += (y - mean_y).powi(2);
    }

    let rmse_rad = if invalid && !ss_res.is_finite() {
        f64::INFINITY
    } else {
        (ss_res / samples.len() as f64).sqrt()
    };
    let r_squared = if ss_tot > 1e-12 {
        1.0 - ss_res / ss_tot
    } else {
        1.0
    };

    FitCandidate {
        name: model.name().to_string(),
        model,
        rmse_rad,
        rmse_deg: rmse_rad.to_degrees(),
        r_squared,
        predicted_rad,
    }
}

fn wrap_angle(mut a: f64) -> f64 {
    let pi = std::f64::consts::PI;
    let tau = std::f64::consts::TAU;
    while a > pi {
        a -= tau;
    }
    while a < -pi {
        a += tau;
    }
    a
}

/// Compact `f64` Levenberg-Marquardt optimizer using forward finite-difference Jacobians.
fn lm_optimize<const P: usize, F, C>(
    params: &mut [f64; P],
    max_iters: usize,
    mut residual_fn: F,
    mut clamp_fn: C,
) -> f64
where
    F: FnMut(&[f64; P], &mut Vec<f64>),
    C: FnMut(&mut [f64; P]),
{
    let mut r = Vec::new();
    let mut r_pert = Vec::new();
    let mut r_trial = Vec::new();
    clamp_fn(params);
    residual_fn(params, &mut r);
    let m = r.len();
    if m == 0 {
        return f64::INFINITY;
    }
    let mut cost: f64 = r.iter().map(|v| v * v).sum();
    let mut lambda = 1e-2f64;
    let eps = 1e-6f64;

    for _ in 0..max_iters {
        let mut jtj = [[0.0f64; P]; P];
        let mut jtr = [0.0f64; P];
        let mut jac_col = vec![vec![0.0f64; m]; P];

        for j in 0..P {
            let mut p2 = *params;
            let h = eps * (1.0 + params[j].abs());
            p2[j] += h;
            clamp_fn(&mut p2);
            let actual_h = p2[j] - params[j];
            if actual_h.abs() < 1e-12 {
                continue;
            }
            residual_fn(&p2, &mut r_pert);
            for i in 0..m {
                jac_col[j][i] = (r_pert[i] - r[i]) / actual_h;
            }
        }

        for j in 0..P {
            for k in 0..P {
                let mut acc = 0.0;
                for i in 0..m {
                    acc += jac_col[j][i] * jac_col[k][i];
                }
                jtj[j][k] = acc;
            }
            let mut g = 0.0;
            for i in 0..m {
                g += jac_col[j][i] * r[i];
            }
            jtr[j] = -g;
        }

        for j in 0..P {
            jtj[j][j] += lambda * (jtj[j][j].max(1e-6));
        }

        let Some(delta) = solve_gauss_nxn(&jtj, &jtr) else {
            lambda *= 10.0;
            if lambda > 1e8 {
                break;
            }
            continue;
        };

        let mut trial = *params;
        for j in 0..P {
            trial[j] += delta[j];
        }
        clamp_fn(&mut trial);
        residual_fn(&trial, &mut r_trial);
        let trial_cost: f64 = r_trial.iter().map(|v| v * v).sum();

        if trial_cost.is_finite() && trial_cost < cost {
            let improvement = (cost - trial_cost).abs();
            *params = trial;
            std::mem::swap(&mut r, &mut r_trial);
            cost = trial_cost;
            lambda = (lambda * 0.3).max(1e-9);
            if improvement < 1e-10 {
                break;
            }
        } else {
            lambda *= 5.0;
            if lambda > 1e8 {
                break;
            }
        }
    }

    cost
}

fn solve_linear_2d<I>(motor_pairs: &[(f64, f64)], targets: I) -> Result<[f64; 3], String>
where
    I: Iterator<Item = f64>,
{
    let mut a = [[0.0f64; 3]; 3];
    let mut b = [0.0f64; 3];
    for (&(m0, m1), y) in motor_pairs.iter().zip(targets) {
        let row = [m0, m1, 1.0];
        for r in 0..3 {
            for c in 0..3 {
                a[r][c] += row[r] * row[c];
            }
            b[r] += row[r] * y;
        }
    }
    solve_gauss_nxn(&a, &b).ok_or_else(|| "Singular 2D differential sample matrix".to_string())
}

fn solve_gauss_nxn<const N: usize>(mat: &[[f64; N]; N], rhs: &[f64; N]) -> Option<[f64; N]> {
    let mut a = *mat;
    let mut b = *rhs;

    for col in 0..N {
        let mut pivot_row = col;
        let mut max_val = a[col][col].abs();
        for row in (col + 1)..N {
            let v = a[row][col].abs();
            if v > max_val {
                max_val = v;
                pivot_row = row;
            }
        }
        if max_val < 1e-12 || !max_val.is_finite() {
            return None;
        }
        if pivot_row != col {
            a.swap(col, pivot_row);
            b.swap(col, pivot_row);
        }
        let diag = a[col][col];
        for row in (col + 1)..N {
            let factor = a[row][col] / diag;
            for k in col..N {
                a[row][k] -= factor * a[col][k];
            }
            b[row] -= factor * b[col];
        }
    }

    let mut x = [0.0f64; N];
    for row in (0..N).rev() {
        let mut sum = b[row];
        for k in (row + 1)..N {
            sum -= a[row][k] * x[k];
        }
        x[row] = sum / a[row][row];
        if !x[row].is_finite() {
            return None;
        }
    }
    Some(x)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pseudo_noise(i: usize, amp: f64) -> f64 {
        let x = ((i as f64) * 12.9898).sin() * 43758.5453;
        (x.fract() * 2.0 - 1.0) * amp
    }

    #[test]
    fn fits_linear_gear_under_noise() {
        let samples: Vec<(f64, f64)> = (0..64)
            .map(|i| {
                let x = i as f64 * 0.1;
                let y = 0.25 * x - 0.3 + pseudo_noise(i, 0.002);
                (x, y)
            })
            .collect();

        let report = fit_kinematics_1d(&samples).unwrap();
        let best = report.best().unwrap();
        assert_eq!(best.name, "LinearGear");
        assert!(best.rmse_deg < 0.5, "rmse_deg={}", best.rmse_deg);
        match best.model {
            KinematicModel::LinearGear { ratio, offset } => {
                assert!((ratio - 0.25).abs() < 0.01);
                assert!((offset + 0.3).abs() < 0.01);
            }
            _ => panic!("expected LinearGear"),
        }
    }

    #[test]
    fn fits_eccentric_cam_under_noise() {
        let r = 1.0;
        let e = 0.35;
        let ph = 0.4;
        let off = -0.15;
        let samples: Vec<(f64, f64)> = (0..80)
            .map(|i| {
                let x = i as f64 * std::f64::consts::TAU / 80.0;
                let a = x + ph;
                let y = off + (e * a.sin()).atan2(r + e * a.cos()) + pseudo_noise(i, 0.002);
                (x, y)
            })
            .collect();

        let report = fit_kinematics_1d(&samples).unwrap();
        let cam = report
            .candidates
            .iter()
            .find(|c| c.name == "EccentricCam")
            .expect("EccentricCam candidate missing");
        let lin = report
            .candidates
            .iter()
            .find(|c| c.name == "LinearGear")
            .expect("LinearGear candidate missing");
        assert!(cam.rmse_deg < 0.5, "cam rmse_deg={}", cam.rmse_deg);
        assert!(cam.rmse_deg < lin.rmse_deg);
    }

    #[test]
    fn fits_four_bar_linkage_beats_linear() {
        let (l1, l2, l3, l4, phase, out_off, branch) = (1.0, 0.35, 1.0, 0.6, 0.2, 0.1, 1i8);
        let samples: Vec<(f64, f64)> = (0..64)
            .map(|i| {
                let x = -0.6 + i as f64 * 0.04;
                let y = eval_four_bar(l1, l2, l3, l4, x + phase, branch).unwrap()
                    + out_off
                    + pseudo_noise(i, 0.0015);
                (x, y)
            })
            .collect();

        let report = fit_kinematics_1d(&samples).unwrap();
        let fb = report
            .candidates
            .iter()
            .find(|c| c.name == "FourBarLinkage")
            .expect("FourBarLinkage candidate missing");
        let lin = report
            .candidates
            .iter()
            .find(|c| c.name == "LinearGear")
            .expect("LinearGear candidate missing");
        assert!(fb.rmse_deg < 1.0, "four_bar rmse_deg={}", fb.rmse_deg);
        assert!(fb.rmse_deg < lin.rmse_deg, "four_bar should beat linear");
        let ini = fb.model.format_ini_section();
        assert!(ini.contains("four_bar_linkage"));
    }

    #[test]
    fn fits_coupled_differential_2d() {
        let m = [[0.5, 0.5], [0.5, -0.5]];
        let off = [0.1, -0.2];
        let mut motor_pairs = Vec::new();
        let mut out_pairs = Vec::new();
        for i in 0..40 {
            let m0 = (i as f64 * 0.23).sin() * 1.5;
            let m1 = (i as f64 * 0.37).cos() * 1.2;
            let o0 = m[0][0] * m0 + m[0][1] * m1 + off[0] + pseudo_noise(i, 0.001);
            let o1 = m[1][0] * m0 + m[1][1] * m1 + off[1] + pseudo_noise(i + 100, 0.001);
            motor_pairs.push((m0, m1));
            out_pairs.push((o0, o1));
        }

        let fit = fit_coupled_differential(&motor_pairs, &out_pairs).unwrap();
        assert_eq!(fit.name, "CoupledDifferential");
        assert!(fit.rmse_deg < 0.5, "diff rmse_deg={}", fit.rmse_deg);
        match fit.model {
            KinematicModel::CoupledDifferential { matrix, offsets } => {
                assert!((matrix[0][0] - 0.5).abs() < 0.01);
                assert!((matrix[1][1] + 0.5).abs() < 0.01);
                assert!((offsets[0] - 0.1).abs() < 0.01);
                assert!((offsets[1] + 0.2).abs() < 0.01);
            }
            _ => panic!("expected CoupledDifferential"),
        }
    }

    #[test]
    fn promotes_lut_fallback_on_non_analytical_curve() {
        let samples: Vec<(f64, f64)> = (0..96)
            .map(|i| {
                let x = i as f64 * std::f64::consts::TAU / 96.0;
                let y = 0.6 * (3.0 * x).sin() + 0.4 * (5.0 * x).cos() + 0.25 * (2.0 * x).sin();
                (x, y)
            })
            .collect();

        let report = fit_kinematics_1d(&samples).unwrap();
        assert!(report.used_lut_fallback, "expected LUT fallback to trigger");
        assert_eq!(report.best().unwrap().name, "LutTransmission");
        assert!(report.best().unwrap().rmse_deg < 5.0);
    }
}
