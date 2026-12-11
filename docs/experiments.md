# Scientific Experiment & Ablation Log

Every performance claim in `README.md` MUST trace back to a logged entry below.

---

## Template

### EXP-00X: `<Short Title>`
- **Date / Commit:** `YYYY-MM-DD` / `<short-sha>`
- **Hardware:** `Pi 5 4GB` / `Windows Tower` / `Mac` / `Arduino Uno`
- **Hypothesis:** *What change we are testing and the expected quantitative effect.*
- **Setup & Metrics:** *Dataset/clip, sampling rate, metrics (p50/p95 ms, FPS, RMS px error, overshoot %, settling time).*
- **Measured Result:**
  | Variant | Metric 1 | Metric 2 | Notes |
  | :--- | :---: | :---: | :--- |
  | Baseline | — | — | — |
  | Candidate | — | — | — |
- **Verdict & Failure Modes:** *Keep / reject, plus honest observations of edge cases or regressions.*

---

## Planned December Ablations *(Aligned with [ADR 002](adr/002-course-aligned-vision-daq.md) & [Course Map](course-mapping.md))*
1. **EXP-001 (Control — FYS4240 L12):** *(Logged below)* Bang-Bang with Hysteresis vs. Discrete PID + 500 ms serial-loss watchdog at 100 Hz.
2. **EXP-002 (Estimation & Filtering — FYS4240 L7/L11):** Raw Bearing Error vs. Moving Average vs. Alpha Filter vs. C++ Eigen Kalman Filter — RMS angular error, phase lag against an offline zero-phase (`scipy.signal.filtfilt`) reference, and smoothness under short occlusion.
3. **EXP-003 (Edge AI — TEK5030 W05):** PyTorch FP32 vs. ONNX Runtime FP32 vs. ONNX INT8 on Raspberry Pi 5 — latency (p50/p95 ms), FPS, and detector confidence drift.
4. **EXP-004 (3D Geometry & Fusion — TEK5030 W02/W06/W08/W09):** Uncalibrated pixel error vs. chessboard-calibrated camera (`K`, distortion) + $T_{CL} \in SE(3)$ RPLIDAR A1 projection (naive bbox mean depth vs. 1D RANSAC inlier depth) — metric distance error ($Z$ in meters) and outlier rejection rate.
5. **EXP-005 (Serial DAQ Framing — FYS4240 L3–L6):** *(Logged below)* ASCII CSV vs. Fixed-Size Packed Binary serial framing at `115200` baud with Producer–Consumer queue drop verification.

---

## Logged Experiments

### EXP-001: 100 Hz Closed-Loop Pan Step Response — Bang-Bang vs. Discrete PID + 500 ms Watchdog
- **Date / Commit:** `2026-12-11` / `0871a25` *(HIL run via `scripts/run_exp_control_daq.py --port COM3`)*
- **Hardware:** `ESP32-S3 N16R8 (240 MHz, 100 Hz LEDC loop)` + `Windows Tower (COM3, 115200 baud)`
- **Hypothesis:** Bang-Bang with Schmitt-trigger hysteresis (`on=2.0°`, `off=0.86°`, `90 deg/s`) will slew fast but leave a steady-state deadband bias, whereas velocity-form `DiscretePid` with conditional anti-windup will eliminate steady-state bias and reduce RMS tracking error; cutting host packets must trigger `STATUS_WATCHDOG_TRIPPED` near `500 ms` and smoothly return to `HOME (90.0°)`.
- **Setup & Metrics:** `+25.0°` Pan step (`90.0° → 65.0°`) with 30 Hz simulated bearing updates (`σ = 0.25°` Gaussian noise), 100 Hz MCU control & binary telemetry (`assets/exp001_step_response.png`).
- **Measured Result:**
  | Variant | Rise Time (10–90%) | Overshoot % | Settling (±1.5°) | Steady RMS Error | Watchdog Trip |
  | :--- | :---: | :---: | :---: | :---: | :---: |
  | Bang-Bang (`on=2.0°`, `off=0.86°`, `90°/s`) | `219.0 ms` | `0.00%` | `281.0 ms` | `0.700°` | — |
  | PID Untuned (`Kp=220, Ki=30, Kd=0`) | `453.0 ms` | `3.21%` | `563.0 ms` | `0.663°` | — |
  | PID Tuned (`Kp=140, Ki=15, Kd=8`) + Watchdog | `828.0 ms` | `3.10%` | `1047.0 ms` | **`0.536°`** | **`469.0 ms` → `90.0°`** |
- **Verdict & Failure Modes:** **Keep `MODE_PID` as default** (23.4% lower steady-state RMS error than Bang-Bang, eliminates `~0.7°` hysteresis bias, and verified 500 ms watchdog smooth homing). *Observed nuance:* Because camera updates arrive at `30 Hz` while the MCU runs at `100 Hz`, error holds constant for 2–3 ticks and jumps on the next frame, creating brief derivative kicks (`Kd=8`) that slowed rise time relative to `Kd=0`. Adding a low-pass derivative filter or feeding Kalman-predicted bearing (`EXP-002`) removes this step-kick.

### EXP-005: 115200 Baud Serial Framing & Producer–Consumer DAQ — ASCII CSV vs. Packed Binary CRC-8
- **Date / Commit:** `2026-12-11` / `0871a25` *(HIL run via `scripts/run_exp_control_daq.py --port COM3 --exp005-sec 3.0`)*
- **Hardware:** `ESP32-S3 N16R8` ↔ `Windows Tower` (`115200` baud 8N1) + `sentinel_ai.daq_logger.DaqLogger` (queue cap `1024`)
- **Hypothesis:** Fixed-size packed binary framing (`18 B` cmd / `26 B` tlm + CRC-8) with binary DAQ logging (`29 B/record`) will cut disk footprint by ~50% vs. ASCII CSV while sustaining `~100 Hz` with `0` Producer–Consumer queue drops and deterministic `10.000 ms` MCU ticks.
- **Setup & Metrics:** 3.0 s continuous 100 Hz MCU telemetry + 50 Hz host commands, measuring wire bytes/packet, on-disk bytes/sample, host parse p50/p95 µs, MCU `micros()` tick interval p50/p95 ms, and `DaqLogger` drops (`assets/exp005_serial_framing.png`).
- **Measured Result:**
  | Variant | Measured Hz | Wire RX B/pkt | Disk B/sample | Host Parse (p50 / p95) | MCU Δt (p50 / p95) | DAQ Drops |
  | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
  | ASCII CSV (fixed-point, no CRC) | `99.33 Hz` | `27.0 B` | `60.31 B` | `4.0 / 6.1 µs` | `10.000 / 10.004 ms` | `0 / 298` |
  | Packed Binary (`0xAA 0x55` + CRC-8) | **`99.67 Hz`** | **`26.0 B`** | **`29.00 B`** (`-51.9%`) | `15.4 / 25.6 µs` | **`10.000 / 10.000 ms`** | **`0 / 299`** |
- **Verdict & Failure Modes:** **Keep Packed Binary CRC-8 as production protocol** — cuts DAQ disk size by **51.9%** (`2.08×` smaller), guarantees **CRC-8 frame integrity**, achieves **`0.000 ms` p95 MCU tick jitter**, and sustains `0` Producer–Consumer queue drops. *Observed trade-off:* Pure-Python bit-by-bit CRC-8 (`15.4 µs` p50) is slower than C-implemented `str.split()` (`4.0 µs`), though still <0.2% of a 10 ms budget; a 256-entry lookup table or C++ host parser eliminates that overhead entirely.
