# Sentinel Turret

[![CI](https://github.com/Karsten-Olsen/sentinel-turret/actions/workflows/ci.yml/badge.svg)](https://github.com/Karsten-Olsen/sentinel-turret/actions/workflows/ci.yml)

A 2-axis pan-tilt camera and 2D LiDAR tracking rig built on a Raspberry Pi 5 and an ESP32-S3. The Pi 5 handles face detection, camera–LiDAR depth fusion, and state estimation; the ESP32-S3 runs a deterministic 100 Hz closed-loop servo controller over a binary CRC-8 serial link.

<table>
  <tr>
    <td align="center" width="50%">
      <img src="assets/demo.gif" alt="Sentinel Turret tracking demo" /><br />
      <sub>Closed-loop tracking demo (Pi 5 + ESP32-S3 + isolated UBEC inside the custom PLA enclosure).</sub>
    </td>
    <td align="center" width="50%">
      <img src="assets/hardware_rig.jpg" alt="3D-printed Sentinel Turret chassis" /><br />
      <sub>Custom SolidWorks 2-part vented PLA enclosure locking the RPLIDAR A1 and 2-axis thrust-ring C922 gimbal.</sub>
    </td>
  </tr>
</table>

## Architecture

```mermaid
flowchart LR
    CAM["Logitech C922\n(640x480 @ 30 FPS)"] --> DET["ONNX Runtime INT8\n(YuNet + Drift Monitor)"]
    DET --> KF["2D Kalman Filter\n(World-Frame Pan/Tilt)"]
    LIDAR["RPLIDAR A1\n(360 deg 2D Scan)"] --> FUSE["SE(3) + 1D RANSAC\n(Target Depth)"]
    KF --> FUSE
    KF <-->|"Binary CRC-8\n115200 baud"| MCU["ESP32-S3\n(100 Hz PID + 500 ms Watchdog)"]
    MCU -->|"14-bit LEDC PWM"| SERVO["2x MG90S Servos\n(Isolated 5V UBEC)"]
    FUSE --> HUD["Web HUD & DAQ Logger"]
```

Why split across two processors: Linux scheduling jitter makes tight PWM/control loops unreliable, so all motor timing, mechanical angle clamps (`Pan 20–160°`, `Tilt 40–140°`), and a 500 ms serial-loss homing watchdog live on the ESP32-S3.

<p align="center">
  <img src="assets/live_hud.jpg" alt="Sentinel Turret live web telemetry HUD" width="760" /><br />
  <sub>Live browser telemetry HUD (<code>scripts/live_preview.py</code>): 30 FPS stream, 2D RPLIDAR + 1D RANSAC radar (12/12 green inliers), error oscilloscope, live PID/Kalman tuning, and Pi 5 SoC thermal monitor (50.7°C).</sub>
</p>

## Hardware & CAD

- **Compute:** Raspberry Pi 5 (4 GB, Active Cooler, Debian Trixie, Wi-Fi)
- **MCU:** ESP32-S3 N16R8 running native 14-bit 50 Hz LEDC PWM (dual PlatformIO target also supports Arduino Uno)
- **Sensors:** Logitech C922 (focus locked at `0`, chessboard-calibrated to `0.157 px` RMS) + Slamtec RPLIDAR A1
- **Actuators & Mechanics:** 2× MG90S metal-gear servos, custom 3D-printed 3-point thrust-ring gimbal and rigid 2-part vented PLA base
- **Power:** Separate USB-C supply for Pi 5; isolated `19V → LM2596S 5V` buck converter with a `1000µF` bulk capacitor for the servos (common GND, no servo current on logic rails)

## Measured Benchmarks

All runs, hardware details, and failure notes are logged in [docs/experiments.md](docs/experiments.md).

| Area | Comparison | Measured Result |
| :--- | :--- | :--- |
| **Control (EXP-001)** | Bang-Bang hysteresis vs. 100 Hz discrete PID | Steady RMS `0.700° → 0.536°` (`-23%`); watchdog tripped at `499.9 ms` and homed cleanly |
| **Filtering (EXP-002)** | Moving avg / alpha vs. 4-state Eigen3 Kalman | `0.0 ms` phase lag vs. `33.3 ms`; `0.644°` visible RMS (`3.4×` less jitter than raw) |
| **Edge AI (EXP-003)** | OpenCV DNN vs. ONNX Runtime (FP32 / INT8, `640×640`) | ONNX Runtime INT8: `19.3 ms` p50 (`51.2 FPS`), `98 KB`, conf `0.892` vs. `0.918` FP32 |
| **Sensor Fusion (EXP-004)** | Uncalibrated + mean depth vs. calibrated + 1D RANSAC | Bearing bias `3.35° → 0.013°`; depth MAE under 37% wall clutter `51–107 cm → 0.3–0.9 cm` |
| **Serial / DAQ (EXP-005)** | ASCII CSV vs. packed binary CRC-8 @ 100 Hz | `10.000 / 10.004 ms` MCU loop, `0` dropped samples, `29 B/sample` vs. `62 B/sample` (`-53%`) |
| **Thermals (EXP-006)** | 4-thread 30 Hz AI vs. 2-thread 15/10 Hz + Kalman bridge | Enclosed Pi 5 SoC dropped from `84.2°C` (throttling) to `71.0°C` at full tracking rate |

<table>
  <tr>
    <td align="center" width="50%">
      <img src="assets/exp001_step_response.png" alt="EXP-001 step response" /><br />
      <sub>EXP-001: 100 Hz ESP32-S3 step response and 500 ms watchdog homing.</sub>
    </td>
    <td align="center" width="50%">
      <img src="assets/exp002_filter_ablation.png" alt="EXP-002 Kalman filter ablation" /><br />
      <sub>EXP-002: Constant-velocity Kalman vs. moving average and alpha filters.</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="assets/exp003_onnx_benchmark.png" alt="EXP-003 ONNX benchmark on Pi 5" /><br />
      <sub>EXP-003: Pi 5 ARM64 runtime comparison (ONNX Runtime INT8 vs. OpenCV INT8).</sub>
    </td>
    <td align="center" width="50%">
      <img src="assets/exp004_lidar_fusion.png" alt="EXP-004 LiDAR RANSAC fusion" /><br />
      <sub>EXP-004: Calibrated bearing accuracy and 1D RANSAC wall rejection.</sub>
    </td>
  </tr>
</table>

## Bench Notes & Things That Broke

- **INT8 isn't automatically faster:** Running the exact same quantized YuNet `.onnx` file in OpenCV 5.1 DNN dropped throughput from `27.4 FPS` (FP32) down to `8.7 FPS` (`115 ms`) due to unoptimized ARM64 dequantize/requantize ops. Switching to ONNX Runtime's ARM64 NEON kernels brought it to `19.3 ms` (`51.2 FPS`).
- **MG90S deadband hunting:** Because the servo update (`angle += w * dt`) already integrates velocity, keeping `Ki > 0` caused slow creep inside the MG90S gear deadband. Setting live `Ki = 0` (`Kp = 175, Kd = 10`) with a `0.7°` deadband eliminated steady-state buzzing.
- **World-frame Kalman state:** Filtering raw pixel error made the estimator fight the turret's own pan/tilt rotation. Moving the 4-state filter into world-frame turret angles (`cur_angle + sign * bearing_err`) decoupled target motion from gimbal motion.
- **PLA enclosure thermals:** Continuous 4-thread 30 Hz inference pushed the enclosed Pi 5 to `84.2°C`. Switching ONNX Runtime to 2 threads at 15 Hz (with a `67°C` governor stepping to 10 Hz) while keeping Kalman at 30 Hz and ESP32-S3 PID at 100 Hz brought steady-state temperature down to `71.0°C`.
- **UVC focus lock & ESP32 Arduino Core 4.0:** Locking C922 focus required two separate `v4l2-ctl` calls (`focus_absolute` stays inactive until `focus_automatic_continuous=0` finishes), and `espressif32@9.0.0` removed `driver/mcpwm.h`, so `ESP32Servo` was replaced with native 14-bit LEDC PWM (`firmware/include/servo_driver.h`).

## Repository Layout

- `vision_cpp/` — C++17 core (`CameraModel`, Eigen3 `KalmanFilter2D`, `SE(3)` + 1D RANSAC `LidarCameraFusion`, binary CRC-8 protocol) + CTest suite
- `firmware/` — PlatformIO ESP32-S3 / Uno 100 Hz PID, Bang-Bang, watchdog, and native LEDC servo driver
- `ai_service/` — Python ONNX monitoring (`RuntimeMonitor`), Producer-Consumer `DaqLogger`, bulk RPLIDAR A1 parser, and live tracking pipeline
- `scripts/` — Live web ground station (`live_preview.py`), camera calibrator (`calibrate_camera.py`), and experiment runners (`run_exp*.py`)
- `hardware/cad/` — SolidWorks assemblies, STEP/3MF files for the gimbal and 2-part honeycomb enclosure
- `docs/` — Architecture Decision Records (`docs/adr/`) and experiment logs (`docs/experiments.md`)

## Running Locally

```bash
# C++17 unit tests (5/5)
cmake -S vision_cpp -B vision_cpp/build && cmake --build vision_cpp/build && ctest --test-dir vision_cpp/build --output-on-failure

# Python lint & unit tests (19/19)
python -m pip install -e "./ai_service[dev]"
ruff check ai_service && pytest ai_service/tests
```

On the Raspberry Pi 5:
```bash
cd ai_service && source .venv/bin/activate
python ../scripts/live_preview.py
```
Then open `http://<pi-ip>:8000`.

---

*Development note: Mechanical CAD, electronics integration, camera calibration, and hardware-in-the-loop benchmarking were carried out on the physical rig; AI coding tools were used to accelerate boilerplate, test scaffolding, and visualization scripts, with all algorithms and safety limits verified empirically on hardware.*
