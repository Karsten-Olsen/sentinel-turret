# ADR 001: Split Edge-Perception (Pi 5) & Real-Time Control (MCU) Architecture

- **Status:** Accepted
- **Date:** 2026-11-28
- **Decision Owner:** Human Engineer

## Context
We want a desktop-sized autonomous vision + LiDAR target-tracking rig that demonstrates:
1. Modern C++ computer vision & sensor fusion (`OpenCV` + `Eigen`).
2. Deterministic real-time closed-loop PID control & PC-based data acquisition (DAQ).
3. Production-grade AI inference (`ONNX Runtime`), monitoring, Docker packaging, and hardware-free CI.

## Options Considered
1. **Single-Board Pi 5 Only (Python + GPIO PWM):** Simpler wiring, but Linux user-space scheduling introduces PWM jitter on servos and misses microcontroller firmware/DAQ discipline.
2. **Split Pi 5 (Perception/AI) + Arduino Uno / ESP32-S3 (Real-Time Control) over USB Serial (Chosen):** Clean separation of concerns — deterministic 100 Hz PID & angle clamping on MCU; heavy vision, Kalman filtering, LiDAR projection, and ONNX inference on Pi 5.
3. **Full Mobile Differential-Drive Rover First:** High mechanical/chassis debugging risk inside a 9-day sprint. Better reserved as a v2 chassis upgrade reusing this exact perception + control stack.

## Decision
Adopt **Option 2 (Split Pi 5 + MCU Pan-Tilt Turret)** with:
- Dual PlatformIO environments (`uno` default, `esp32s3` optional).
- Strict power isolation: two separate `5V/5A UBEC` regulators (Pi 5 rail vs. Servo rail + `1000µF` cap, shared GND).
- Hardware-abstraction interfaces so all C++ and Python unit tests execute in GitHub Actions without physical sensors attached.

## Consequences
- **Positive:** Zero servo jitter, clean serial DAQ telemetry protocol, 1-hour desk hardware assembly, reusable for a future mobile rover.
- **Trade-off:** Requires defining and versioning a crisp serial packet protocol between Pi 5 and MCU.
