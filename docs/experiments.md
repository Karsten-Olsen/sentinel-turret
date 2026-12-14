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
2. **EXP-002 (Estimation & Filtering — FYS4240 L7/L11):** *(Logged below)* Raw vs. Moving Average vs. Alpha vs. C++ Eigen Kalman Filter (Q/R ablation) vs. offline zero-phase `scipy.signal.filtfilt` under short occlusion.
3. **EXP-003 (Edge AI — TEK5030 W05):** *(Logged below)* OpenCV DNN vs. ONNX Runtime FP32 vs. INT8 on Raspberry Pi 5 ARM64 CPU — p50/p95 latency, FPS, model size, and confidence drift.
4. **EXP-004 (3D Geometry & Fusion — TEK5030 W02/W06/W08/W09):** *(Logged below)* Uncalibrated pixel error vs. chessboard-calibrated C922 (`0.1567 px` RMS) + $T_{CL}(\psi,\theta) \in SE(3)$ RPLIDAR A1 projection (naive bbox mean vs. 1D RANSAC inlier depth).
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

### EXP-002: Causal Bearing Estimators vs. C++ Eigen Kalman Filter & Zero-Phase Reference Under Occlusion
- **Date / Commit:** `2026-12-11` / `041cfb2` *(run via `scripts/run_exp002_filters.py`, C++ Eigen core verified via `ctest` 4/4 on Pi 5)*
- **Hardware:** `Raspberry Pi 5 (4 GB, C++17 Eigen3)` + `Windows Tower` (30 Hz benchmark & Matplotlib plotting)
- **Hypothesis:** Causal Moving Average (`N=5`) and Alpha (`α=0.30`) filters will smooth jitter but introduce phase lag (`≥33 ms`) and freeze flat during occlusion; a physics-tuned 4-state Constant-Velocity Eigen Kalman filter ($q = \sigma_a^2 \approx 4000\text{ deg}^2/\text{s}^4$ matching peak turn acceleration $|\ddot{\theta}_{\max}| \approx 63\text{ deg/s}^2$) will achieve the lowest overall & visible RMS among all causal estimators with `0.0 ms` phase lag while cutting jitter >3× vs. raw detections.
- **Setup & Metrics:** 10.0 s (`300` frames @ `30 Hz`) multi-frequency walking trajectory (`±15°`, $|\ddot{\theta}_{\max}| \approx 62.6\text{ deg/s}^2$), detector noise `σ = 0.85°`, `0.40 s` (`12`-frame) full occlusion `[4.20 s, 4.60 s]`, evaluated against ground truth and an offline non-causal Butterworth `scipy.signal.filtfilt` reference (`assets/exp002_filter_ablation.png`).
- **Measured Result:**
  | Estimator | Overall RMS | Visible RMS | Occlusion RMS | Phase Lag | Jitter (°/frame) |
  | :--- | :---: | :---: | :---: | :---: | :---: |
  | Raw (Zero-Order Hold) | `0.948°` | `0.784°` | `2.682°` | `0.0 ms` | `1.116°` |
  | Moving Average (`N=5`, causal) | `1.324°` | `1.141°` | `3.415°` | `33.3 ms` | `0.278°` |
  | Alpha Filter (`α=0.30`, causal) | `1.473°` | `1.284°` | `3.701°` | `33.3 ms` | `0.308°` |
  | Eigen KF Under-tuned (`q=60`) | `2.406°` | `2.438°` | `1.520°` | `66.7 ms` | `0.252°` |
  | **Eigen KF Physics-Tuned (`q=4000`)** | **`0.871°`** | **`0.644°`** | `2.892°` | **`0.0 ms`** | **`0.328°`** |
  | *Offline `scipy.signal.filtfilt` (non-causal ref)* | *`0.385°`* | *`0.286°`* | *`1.273°`* | *`0.0 ms`* | *`0.102°`* |
- **Verdict & Failure Modes:** **Keep physics-tuned C++ Eigen `KalmanFilter2D`** — strictly beats every other causal estimator on Overall RMS (`0.871°`), Visible RMS (`0.644°`, `-43.6%` vs. Moving Avg, `-49.8%` vs. Alpha), eliminates the `33.3 ms` causal phase lag (`0.0 ms`), and cuts frame-to-frame jitter **3.4×** vs. raw detections. *Honest failure mode / Q-tuning trade-off:* Setting $q$ too small (`q=60`, underestimating human turn acceleration) causes `66.7 ms` turn lag, whereas a high-$q$ constant-velocity model can overshoot slightly along a tangent if the target curves sharply during a long blind occlusion (fixable in v2 via velocity damping or a Constant-Acceleration state).

### EXP-004: Calibrated Camera Geometry & `SE(3)` + 1D RANSAC LiDAR Depth Fusion
- **Date / Commit:** `2026-12-11` / `eaea720` *(C922 calibration on Pi 5 via `scripts/calibrate_camera.py`, fusion ablation via `scripts/run_exp004_fusion.py`, C++17 Eigen `LidarCameraFusion` verified via `ctest`)*
- **Hardware:** `Logitech C922 (640×480, focus=0)` + `RPLIDAR A1` + `Raspberry Pi 5 (C++17 Eigen3)`
- **Hypothesis:** Replacing an uncalibrated `60°` HFOV pinhole assumption with chessboard-calibrated C922 intrinsics (`K + Brown-Conrady`) will eliminate multi-degree bearing bias, and replacing naive bounding-box mean LiDAR depth with deterministic 1D RANSAC (`inlier_threshold_m = 0.15 m`) after $T_{CL}(\psi,\theta) \in SE(3)$ projection will cut metric distance MAE by >95% under ~37% wall/clutter outliers.
- **Setup & Metrics:** (a) Real 49/49 chessboard calibration (`0.1567 px` RMS, `fx=702.58, fy=702.15, cx=310.65, cy=236.88`, `49.0° × 37.7°` FOV) evaluated over a 165-point image grid; (b) 40 trials × 3 distances (`1.0 m, 1.8 m, 2.8 m`) with 12 target returns (`1.5%` range noise) + 6 background wall returns (`4.5 m`) + 1 foreground clutter hit inside the target bbox (`assets/exp004_lidar_fusion.png`).
- **Measured Result:**
  | Test / Distance | Baseline Variant | Candidate Variant | Outlier Rejection / Gain |
  | :--- | :---: | :---: | :---: |
  | Bearing Error (`640×480` grid) | Uncalibrated `60°` guess: `3.351°` RMS (`5.97°` max) | Calibrated C922 (`K+D`): **`0.013°` calib RMS** (`<0.001°` inv) | **Eliminates `3.35°` RMS bias** |
  | Metric Depth @ `1.0 m` | Naive Bbox Mean: `107.44 cm` MAE | **1D RANSAC:** **`0.30 cm` MAE** | `100.0%` outliers rejected |
  | Metric Depth @ `1.8 m` | Naive Bbox Mean: `82.33 cm` MAE | **1D RANSAC:** **`0.64 cm` MAE** | `100.0%` outliers rejected |
  | Metric Depth @ `2.8 m` | Naive Bbox Mean: `50.85 cm` MAE | **1D RANSAC:** **`0.91 cm` MAE** | `100.0%` outliers rejected |
- **Verdict & Failure Modes:** **Keep calibrated `CameraModel` + `LidarCameraFusion` (`SE(3)` + 1D RANSAC).** Cuts depth MAE from `51–107 cm` down to `< 1 cm` under 37% outliers and eliminates `3.35°` uncalibrated bearing error. *Honest failure modes:* (1) If the target stands `< 0.15 m` from a flat background wall, target and wall merge into a single RANSAC cluster; (2) A single 2D horizontal LiDAR plane only intersects targets within the laser elevation slice, so rigid base mounting + accurate vertical offset measurement (`ΔZ`) are required when panning/tilting far off horizontal.

### EXP-003: Edge AI Inference — OpenCV DNN vs. ONNX Runtime FP32 & INT8 + Confidence Drift on Raspberry Pi 5
- **Date / Commit:** `2026-12-11` / `f1a7e16` *(run live on Raspberry Pi 5 `aarch64` via `scripts/run_exp003_onnx_bench.py`)*
- **Hardware:** `Raspberry Pi 5 (4 GB, ARM Cortex-A76 aarch64, Debian Trixie, Python 3.13, OpenCV 5.1.0, ONNX Runtime 1.32.0)`
- **Hypothesis:** Quantizing the production YuNet face detector (`227.1 KB` FP32 $\to$ `98.1 KB` INT8, `-56.8%` size) and executing with ONNX Runtime's ARM64 INT8 kernels will bring `640×640` inference well under the `33.3 ms` (`30 FPS`) real-time budget with minimal confidence drop (`|Δ| < 0.05`), while `RuntimeMonitor` catches severe optical degradation (`drift_alert=True`).
- **Setup & Metrics:** 100 timed inferences (`20` identical `640×640` C922 frames × `5` repeats after 10 warmup passes) per runtime variant, logged through `sentinel_ai.monitor.RuntimeMonitor(min_confidence_threshold=0.45)`, plus a dim+blur stress pass (`assets/exp003_onnx_benchmark.png`).
- **Measured Result:**
  | Variant | Model Size | Latency (p50 / p95) | Throughput | Mean Confidence | Drift Alert |
  | :--- | :---: | :---: | :---: | :---: | :---: |
  | OpenCV DNN FP32 | `227.1 KB` | `36.37 / 36.61 ms` | `27.4 FPS` | `0.9184` | `False` |
  | OpenCV DNN INT8 *(regression!)* | `98.1 KB` | `115.22 / 115.41 ms` | `8.7 FPS` (`3.17× slower`) | `0.8923` | `False` |
  | ONNX Runtime FP32 | `227.1 KB` | `36.87 / 37.14 ms` | `27.0 FPS` | `0.9184` | `False` |
  | **ONNX Runtime INT8** | **`98.1 KB` (`-56.8%`)** | **`19.29 / 19.55 ms` (`1.91× faster`)** | **`51.2 FPS`** | **`0.8923` (`Δ = -0.0261`)** | `False` |
  | Drift Stress (`Dim + Blur` FP32) | `227.1 KB` | `37.08 / 37.37 ms` | `26.9 FPS` | `0.0000` | **`True` ✓** |
- **Verdict & Failure Modes:** **Adopt ONNX Runtime INT8 for edge deployment** — cuts p50 latency by **47.7%** (`36.87 → 19.29 ms`, **`1.91×` speedup**), lifts `640×640` throughput above the `30 FPS` camera budget (**`51.2 FPS`**), shrinks weights **56.8%**, and incurs only **`-0.0261`** (`-2.8%`) confidence delta (with bit-for-bit confidence agreement between OpenCV and ORT). *Critical runtime discovery:* Running the exact same INT8 `.onnx` file through OpenCV 5.1's DNN backend was **`5.97×` slower (`115.22 ms`, `8.7 FPS`)** than ONNX Runtime (`19.29 ms`) because OpenCV's new graph engine falls back to unoptimized ARM64 QDQ execution — proving you must benchmark the **runtime + quantization pair together**, never assume INT8 is automatically faster!

---

## EXP-006: Enclosed PLA Thermal Profiling & Load Shedding (Live Pi 5 Rig)
- **Date / Hardware / Commit:** 2026-12-12 · Raspberry Pi 5 (4 GB, Active Cooler) sealed inside custom 2-part 3D-printed PLA honeycomb enclosure (`hardware/cad/stl/BOX_AND_LID.STEP`) · `3b06459` / `6ff7a9b`
- **Hypothesis:** Running 4-thread ONNX Runtime INT8 on every single camera frame (`30 Hz`) plus redundant `60×/s` RANSAC and `30 FPS` MJPEG encoding inside an enclosed PLA box drives the Pi 5 into thermal throttling (`≥80°C`). Dropping ONNX to `2` threads at `15 Hz` (with `10 Hz` closed-loop thermal governor above `67°C`), bridging intermediate frames via the `30 Hz` Kalman filter + `100 Hz` ESP32-S3 PID, caching RANSAC at `10 Hz`, and bulk-reading RPLIDAR serial bytes (`read_samples()`) will cut SoC temperature by `>10°C` with zero perceived loss in tracking smoothness.
- **Measured Results (Pi 5 inside closed PLA enclosure):**
  - **Baseline (`4`-thread `30 Hz` ORT + `30 FPS` MJPEG + 5-byte LiDAR reads):** **`84.2°C`** sustained (`vcgencmd get_throttled = 0xe0000` — soft thermal limit reached).
  - **Optimized (`2`-thread `15/10 Hz` Kalman-bridged ORT + `10 Hz` RANSAC + `15 FPS` stream + bulk LiDAR reads):** **`71.0°C`** sustained (**`-13.2°C` drop**, `9°C` below soft-throttle ceiling), `ORT-INT8 | conf=0.89`, smooth `30 Hz` Kalman + `100 Hz` PID lock maintained.
- **Verdict & Failure Modes:** **Shipped to `scripts/live_preview.py` & `sentinel_ai/rplidar_a1.py`.** Keeps SoC well below the `80°C` throttle threshold and enclosure air safely below PLA's `~55–60°C` glass transition. *Honest note:* Idle die temp with script stopped inside the closed box measured `59.8°C` (vs. `~48°C` open-air), confirming enclosure recirculation is the remaining thermal floor; opening fan curve thresholds in `/boot/firmware/config.txt` provides an additional `3–6°C` margin if needed.
