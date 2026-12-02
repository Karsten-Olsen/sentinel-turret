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
1. **EXP-001 (Control — FYS4240 L12):** Bang-Bang with Hysteresis vs. Discrete PID ($K_p, K_i, K_d$ + conditional anti-windup) on calibrated angular error — compare limit-cycle amplitude, overshoot %, and settling time at 100 Hz (plus 500 ms serial-loss watchdog verification).
2. **EXP-002 (Estimation & Filtering — FYS4240 L7/L11):** Raw Bearing Error vs. Moving Average vs. Alpha Filter vs. C++ Eigen Kalman Filter — RMS angular error, phase lag against an offline zero-phase (`scipy.signal.filtfilt`) reference, and smoothness under short occlusion.
3. **EXP-003 (Edge AI — TEK5030 W05):** PyTorch FP32 vs. ONNX Runtime FP32 vs. ONNX INT8 on Raspberry Pi 5 — latency (p50/p95 ms), FPS, and detector confidence drift.
4. **EXP-004 (3D Geometry & Fusion — TEK5030 W02/W06/W08/W09):** Uncalibrated pixel error vs. chessboard-calibrated camera (`K`, distortion) + $T_{CL} \in SE(3)$ RPLIDAR A1 projection (naive bbox mean depth vs. 1D RANSAC inlier depth) — metric distance error ($Z$ in meters) and outlier rejection rate.
5. **EXP-005 (Serial DAQ Framing — FYS4240 L3–L6):** ASCII CSV vs. Fixed-Size Packed Binary serial framing at `115200` baud — bytes/packet, max sustainable Hz, host parse latency, and Producer–Consumer queue drop count under load.
