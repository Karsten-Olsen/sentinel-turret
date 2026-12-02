# ADR 002: Course-Aligned Vision Geometry & DAQ Additions (Option 1)

- **Status:** Accepted
- **Date:** 2026-12-01
- **Decision Owner:** Human Engineer
- **Supersedes / Extends:** [ADR 001](001-system-architecture.md)

## Context
`sentinel-turret` is scheduled for completion inside a ~2-week December sprint and serves as practical preparation for Spring 2027 UiO courses **TEK5030 (Maskinsyn / Computer Vision)** and **FYS4240 (Data Acquisition & Control)**.

Reviewing both course syllabi and exam guides revealed high-leverage concepts missing from the initial scaffold:
- **TEK5030:** Intrinsic camera calibration (`K`, distortion), angular bearing error (decoupling PID gains from resolution), explicit `SE(3)` rigid transform chains (`T_cam_lidar`, `T_base_cam`), and RANSAC outlier rejection for depth association.
- **FYS4240:** Producer–consumer DAQ buffering (decoupling acquisition from disk I/O), MCU hardware timestamping (`micros()`), ASCII vs. packed binary serial framing trade-offs, causal filter comparison (Moving Average / Alpha / Kalman vs. offline zero-phase reference), and Bang-Bang with hysteresis vs. PID control with a serial-loss safety watchdog.

## Options Considered
1. **Option 1 — Lean Course-Aligned Scope (Chosen):** Keep the existing hardware BOM (Pi 5 + Arduino Uno/ESP32-S3 + USB webcam + RPLIDAR A1 + 2× MG90S). Add calibrated camera model + angular error, `SE(3)` extrinsics + 1D RANSAC LiDAR depth, producer–consumer DAQ logger + ASCII/binary serial framing, and expanded `EXP-001`–`EXP-005` ablations.
2. **Option 2 — Full Hardware Coverage (+I2C IMU):** Option 1 plus mounting an I2C IMU (MPU6050 or Arduino Nano 33 BLE Sense) on the tilt bracket to also cover FYS4240 L6/L8–L10 (accelerometer/gyro bias calibration and complementary attitude filtering). Rejected for the 2-week sprint due to extra wiring, mechanical mounting, and firmware risk; deferred to a v2 add-on.
3. **Option 3 — Documentation Only:** Keep the original code scope unchanged and only add a course-mapping doc. Rejected because calibrated angular error, RANSAC depth, and producer–consumer DAQ directly improve turret tracking and reliability with low effort.

## Decision
Adopt **Option 1** with the following contracts:
1. **Calibrated Angular Interface (`vision_cpp/include/sentinel/camera_model.hpp`):** Convert image detections $(u, v)$ to undistorted bearing angles $(\Delta\theta_{\text{pan}}, \Delta\theta_{\text{tilt}})$ using a chessboard-calibrated camera model (`K`, distortion) before feeding the estimator/controller.
2. **Explicit `SE(3)` & RANSAC Depth (`vision_cpp/include/sentinel/lidar_fusion.hpp`):** Transform 2D LiDAR returns into the camera frame via $T_{CL} \in SE(3)$, project into the image with $K$, and reject foreground/background outliers inside target bounding boxes using 1D RANSAC consensus.
3. **Versioned Serial Protocol & Safety Watchdog (`firmware/include/serial_protocol.h`):** Support both human-readable ASCII CSV and fixed-size packed binary packets (with XOR/CRC checksum and MCU `micros()` timestamp) so `EXP-005` can benchmark framing overhead. Enforce a **500 ms serial-loss watchdog** on the MCU that returns servos to safe home `(90°, 90°)` if host packets stop.
4. **Producer–Consumer DAQ Logger (`ai_service/src/sentinel_ai/daq_logger.py`):** Decouple real-time packet/frame ingestion from disk writes using a bounded queue with explicit dropped-sample counters.
5. **80/20 Ownership Preserved:** Interfaces, framing boilerplate, DAQ queueing, and tests are agent-accelerated; core math (Brown-Conrady undistortion, `SE(3)` projection, RANSAC consensus, Eigen Kalman predict/update, Bang-Bang/PID control laws) remains human-owned and co-authored step-by-step.

## Consequences
- **Positive:** Covers ~85% of TEK5030 and FYS4240 exam/lab concepts inside the 2-week window with zero BOM changes; eliminates resolution-coupled PID gains and disk-I/O jitter.
- **Trade-off:** FYS4240 inertial navigation / IMU bias calibration (L8–L10) is intentionally out of scope for v1 and left for course labs or a future v2 IMU mount.
