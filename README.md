# Sentinel Turret — Real-Time Pan-Tilt Vision + 2D LiDAR Autonomous Tracking Rig

> Real-time multi-sensor target tracking and closed-loop visual servoing on **Raspberry Pi 5** + **Arduino Uno / ESP32-S3**, combining **C++17 (`OpenCV` + `Eigen`)**, **quantized ONNX inference with drift monitoring**, **RPLIDAR A1 extrinsic sensor fusion**, and a **100 Hz discrete PID controller**.

<!-- Replace with 15-second live demo GIF on Dec 14 -->
<!-- ![Sentinel Turret Live Demo](assets/demo.gif) -->

## System Architecture

```mermaid
flowchart LR
    CAM["USB Webcam"] --> CV["C++17 Vision Core\n(OpenCV + Eigen Kalman + LiDAR Fusion)"]
    LIDAR["RPLIDAR A1 (360 deg)"] --> CV
    CV --> ONNX["ONNX Runtime AI Module\n(FP32 / INT8 + Drift Monitor)"]
    ONNX --> CV
    CV <-->|"USB Serial (115200 baud)"| MCU["Arduino Uno / ESP32-S3\n(100 Hz Discrete PID + DAQ Telemetry)"]
    MCU --> SERVO["2x MG90S Pan-Tilt Servos\n(Isolated 5V/5A UBEC)"]
    CV --> LOG["DAQ Logger & Telemetry API"]
```

## Hardware Bill of Materials
- **Edge Compute:** Raspberry Pi 5 (4 GB, Active Cooler, 64-bit Debian Trixie)
- **Real-Time Controller:** ESP32-S3 N16R8 *(active, 14-bit LEDC hardware PWM)* or Arduino Uno *(dual PlatformIO config)*
- **Sensors:** Logitech C922 Pro Stream Webcam *(calibrated `0.1567 px` RMS)* + RPLIDAR A1 360° 2D Laser Scanner
- **Actuators & CAD:** 2× MG90S Metal-Gear Micro Servos + custom 3D-printed 3-point thrust-ring pan-tilt turret (`hardware/cad/`)
- **Power Isolation:** Independent USB-C rail for Pi 5 + isolated `19V → 5V/5A UBEC` + `1000µF` cap for MG90S servo rail (common GND)

## Benchmark Results *(All claims verified in [docs/experiments.md](docs/experiments.md))*

| Experiment / Subsystem | Hardware | Latency / Timing | Throughput / Storage | Key Verified Engineering Gain |
| :--- | :--- | :---: | :---: | :--- |
| **EXP-001:** Control (`Bang-Bang` vs. `DiscretePid`) | ESP32-S3 + Pi 5 | `10.000 ms` loop (`499.9 ms` watchdog) | `100.0 Hz` MCU | **`-23.4%`** steady RMS (`0.700° → 0.536°`), verified auto-home |
| **EXP-002:** Filtering (`Raw/MA/Alpha` vs. `Eigen KF`) | Pi 5 C++17 Eigen3 | **`0.0 ms` phase lag** (vs. `33.3 ms`) | `30 Hz` vision | **`-43.6%`** RMS vs. MA, **`-49.8%`** vs. Alpha, **`3.4×`** less jitter |
| **EXP-003:** Edge AI (`ONNX FP32` vs. `ONNX INT8`) | Pi 5 ARM64 CPU | **`19.29 / 19.55 ms`** (`p50/p95`) | **`51.2 FPS`** (`98.1 KB`) | **`1.91×` speedup**, `-56.8%` size, `Δconf = -0.026` *(vs. OpenCV INT8 `115.2 ms`)* |
| **EXP-004:** Calibration + `SE(3)` & 1D RANSAC Fusion | C922 + RPLIDAR A1 | `0.1567 px` calib RMS (`49/49`) | `100%` outlier rejection | Bearing `3.35° → 0.013°`; Depth MAE `51–107 cm → 0.3–0.9 cm` |
| **EXP-005:** Serial DAQ (`ASCII CSV` vs. `Binary CRC-8`) | ESP32-S3 ↔ Pi 5 | `10.000 / 10.004 ms` MCU Δt | **`29.0 B/sample`** (`0` drops) | **`-53.4%`** DAQ disk size (`2.14×`), `100.0 Hz`, CRC-8 verified |

## Engineering Decisions & Trade-offs
See [docs/adr/001-system-architecture.md](docs/adr/001-system-architecture.md), [docs/adr/002-course-aligned-vision-daq.md](docs/adr/002-course-aligned-vision-daq.md), [docs/course-mapping.md](docs/course-mapping.md), and [docs/experiments.md](docs/experiments.md) for documented hypotheses, ablations, plots (`assets/exp00*.png`), and honest failure modes.

## Quickstart (Hardware-Free CI / Dev Mode)

```bash
# 1. C++ Vision Core tests
cmake -S vision_cpp -B vision_cpp/build && cmake --build vision_cpp/build && ctest --test-dir vision_cpp/build --output-on-failure

# 2. Python AI & Monitoring tests
cd ai_service && python -m pip install -e ".[dev]" && pytest
```
