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

## Planned December Ablations
1. **EXP-001:** Discrete PID Tuning ($K_p, K_i, K_d$ + anti-windup) — step response overshoot & settling time at 100 Hz.
2. **EXP-002:** Raw Pixel Error vs. C++ Eigen Kalman-Filtered Tracking — smoothness & jitter under occlusion.
3. **EXP-003:** PyTorch FP32 vs. ONNX Runtime FP32 vs. ONNX INT8 on Raspberry Pi 5 — latency (p50/p95), FPS, and confidence drift.
4. **EXP-004:** Camera-only vs. Camera + RPLIDAR A1 Extrinsic Fusion — metric distance error ($Z$ in meters).
