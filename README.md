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
- **Edge Compute:** Raspberry Pi 5 (4 GB, Active Cooler)
- **Real-Time Controller:** Arduino Uno *(default)* or ESP32-S3 N16R8 *(dual PlatformIO config)*
- **Sensors:** USB Webcam + RPLIDAR A1 360° 2D Laser Scanner
- **Actuators & Display:** 2× MG90S Metal-Gear Micro Servos + 0.91" OLED
- **Power Isolation:** 2× independent 5V/5A UBEC regulators (Pi 5 rail vs. Servo rail + 1000µF cap, common GND)

## Benchmark Results *(Populated via `docs/experiments.md`)*

| Stage / Variant | Hardware | Latency (p50 / p95) | Throughput | Tracking / Control Metric |
| :--- | :--- | :---: | :---: | :--- |
| Baseline Detector (PyTorch FP32) | Pi 5 CPU | *TBD* | *TBD* | *Baseline mAP / confidence* |
| Optimized Detector (ONNX INT8) | Pi 5 CPU | *TBD* | *TBD* | *Speedup + drift delta* |
| Closed-Loop PID (Raw vs. Kalman) | Uno + Pi 5 | *TBD* | 100 Hz MCU | *Overshoot % & settling time* |

## Engineering Decisions & Trade-offs
See [docs/adr/001-system-architecture.md](docs/adr/001-system-architecture.md) and [docs/experiments.md](docs/experiments.md) for documented hypotheses, ablations, and failure modes.

## Quickstart (Hardware-Free CI / Dev Mode)

```bash
# 1. C++ Vision Core tests
cmake -S vision_cpp -B vision_cpp/build && cmake --build vision_cpp/build && ctest --test-dir vision_cpp/build --output-on-failure

# 2. Python AI & Monitoring tests
cd ai_service && python -m pip install -e ".[dev]" && pytest
```
