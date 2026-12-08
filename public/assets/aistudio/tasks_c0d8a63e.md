# Tasks: `bareConfig` 1-Click Auto-Calibration and Host-Side Kinematic Fitting

## 1. Host-Side `f64` Kinematic Model Fitter
- [ ] 1.1 Implement `kinematics_fit.rs` in `bareConfig/src/engine/` with `f64` Levenberg–Marquardt / least-squares fitters for `LinearGear`, `EccentricCam`, `FourBarLinkage`, `CoupledDifferential`, and `LutTransmission<N>` fallback + RMSE ranking.
- [ ] 1.2 Add unit tests verifying recovery of `LinearGear`, `EccentricCam`, `FourBarLinkage`, `CoupledDifferential`, and fallback `LutTransmission` under synthetic noise.

## 2. 1-Click Auto-Calibrate Orchestrator & UI
- [ ] 2.1 Implement the 6-stage `AutoCalibrate` state machine in `bareConfig/src/engine/worker.rs` (including abort/emergency-stop handling and `{board_name}-{profile_name}.cfg` commit).
- [ ] 2.2 Add **1-Click Auto-Calibrate** and **Detect Kinematics** UI (live stage progress + measured-vs-fitted `egui_plot` overlay + temporary calibration sensor toggle) in `bareConfig/src/studio/calibration.rs`.
- [ ] 2.3 Expose `bareconfig_auto_calibrate` and `bareconfig_fit_kinematics` in `bareConfig/src/mcp/tools.rs` with unit tests.

## 3. Verification & Documentation
- [ ] 3.1 Run `cargo test -p bareconfig --target x86_64-unknown-linux-gnu` and verify WASM build (`cargo check --target wasm32-unknown-unknown` or `trunk build`).
- [ ] 3.2 Update `barefoc.github.io/docs/tools/bareconfig/workbench_and_tuning.md` and `PORTING_STATUS.md`, archive, and commit.
