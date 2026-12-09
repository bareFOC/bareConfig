# Change: `bareConfig` 1-Click Auto-Calibration Wizard and Host-Side Kinematic Model Fitting

## Why

End-users should not have to manually run 5 separate calibration commands, measure 4-bar linkage lengths with calipers, or hand-compute differential coupling matrices. Moving nonlinear kinematic model fitting (`f64` Levenberg–Marquardt) and multi-stage calibration orchestration into `bareConfig` keeps MCU Flash lean while giving users a single-click, visually verified commissioning experience across Desktop, WebAssembly, and MCP.

## What Changes

- **6-Stage 1-Click Auto-Calibration Wizard (`bareConfig`):**
  - Add an orchestrated **Auto-Calibrate** workflow in `bareConfig/src/studio/calibration.rs`, `worker.rs`, and `bareconfig-mcp-server` (`bareconfig_auto_calibrate`):
    1. **Pre-Flight:** Check `Vbus`, disarmed state, and sensor health (0 CRC/Mag faults).
    2. **Sensor Setup:** Optional `Scan Sensors` + TMAG5273 360° off-axis ellipse gain/offset calibration.
    3. **FOC Alignment:** Trigger `AutonomousCalibrator` for `zero_angle`, `sensor_dir`, and `pole_pairs`.
    4. **Workspace & Homing:** 1-DOF $\pm$stop probing or 2-DOF `CoupledDifferential` + $K$-ray `BoundaryLut2D` (or Freedrive trace) + auto-selected `HomingMode` (`AbsoluteOnce` vs `CornerAtBoot`).
    5. **Outer-Loop Auto-Tune:** Bounded step test suggesting PID gains (or ADRC $\omega_c, \omega_o, b_0$ when enabled).
    6. **Commit & Backup:** Send `CMD_SAVE_CONFIG` (`0x55`) and write `{board_name}-{profile_name}.cfg`.
- **Host-Side `f64` Kinematic Model Fitter (`bareConfig/src/engine/kinematics_fit.rs`):**
  - Collect `(theta_mot, theta_out, t_us)` samples from a safe MCU sweep or Freedrive motion (supporting temporary output calibration sensors).
  - Fit candidate models in `< 5 ms` (`f64`): `LinearGear`, `EccentricCam`, `FourBarLinkage` (Freudenstein), `CoupledDifferential` ($2 \times 2$ matrix), and automatic `LutTransmission<N>` fallback.
  - Rank models by RMSE / $R^2$, render an interactive measured-vs-fitted overlay plot in `bareConfig` Studio, and write the selected model to Flash + `{board_name}-{profile_name}.cfg` in one click.

## Impact

- Affected crate: `bareConfig` (`src/engine/`, `src/studio/calibration.rs`, `src/mcp/tools.rs`) and `barefoc.github.io/docs/tools/bareconfig/`.
- Zero MCU Flash bloat (all `f64` nonlinear fitting runs on host/WASM).
