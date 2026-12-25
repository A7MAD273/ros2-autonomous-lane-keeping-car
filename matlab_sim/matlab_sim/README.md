# MCT443s Autonomous Systems — MATLAB / Simulink / Simscape Suite

Standalone MATLAB/Simulink/Simscape Multibody validation suite mirroring `ref_ros2/ros2-autonomous-lane-keeping-car-main/` with exact parameters, sensor noise, EKF covariances, and controllers.

## Folder Structure
- **`AMR_MATLAB_Simulink_Validation_Report_23P0411.docx`** — Final submission report (Section 5.7 & Section 9.1).
- **`setup_paths.m`** — Adds `core/`, `models/`, `scripts/`, and `demo_steps/` to the MATLAB path.
- **`core/`** — Reusable vehicle, sensor, EKF, and control functions:
  - `params.m`: Single source of truth (geometry, inertial tensors, joint limits, sensor noise, EKF, gains).
  - `ackermann_model.m` / `ackermann_dynamic_model.m`: Kinematic & rigid-body dynamic bicycle models + rear electronic differential.
  - `ekf_estimator.m`: 5-state EKF `[px; py; psi; v; omega]` fusing rear-wheel odometry and IMU gyro.
  - `controllers.m`: Speed PI + anti-windup ramp, `heading_hold`, S-curve + `pure_pursuit`, and HC-SR04 obstacle detector.
  - `camera_lane_detector.m`: Synthetic `640×480` camera renderer (Brown distortion + pixel noise) & `polyfit` lane detector.
- **`models/`** — Simulink & Simscape Multibody `.slx` models and builders:
  - `amr_ackermann_sim.slx` / `build_simulink_model.m`
  - `amr_simscape_3d.slx` / `build_simscape_3d.m`
- **`scripts/`** — Main simulation, comparison, verification, and 3D playback scripts:
  - `simulate_task1.m`, `simulate_task2.m`, `compare_kinematic_vs_dynamic.m`, `verify_simulink.m`, `run_simscape_3d.m`, `animate_task_3d.m`
- **`demo_steps/`** — One-click `step1`–`step7` scripts + `DEMO_README.md` for live defense.
- **`plots/`** — Generated PNG figures and 3D MP4 animations.

## Quick Start
In MATLAB (from `matlab_sim/`):
```matlab
setup_paths
step1_run_task1_baseline
```
Or run any script in `demo_steps/` directly (`step1` through `step7`).
