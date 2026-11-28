---
name: scientific-benchmark
description: >-
  Run reproducible latency, accuracy, tracking, or PID step-response benchmarks
  and append verified results to docs/experiments.md. Use when evaluating model
  changes, ONNX quantization, Kalman parameters, or PID gains.
---

# Scientific Benchmark Runbook

## Steps
1. **State Hypothesis First:** Confirm the exact hypothesis, baseline commit/config, and target metrics (FPS, p50/p95 ms, RMS pixel error, % overshoot, settling time, or confidence drift) before running.
2. **Capture Environment:** Record host (`Windows Tower`, `Mac`, or `Raspberry Pi 5`), commit SHA (`git rev-parse --short HEAD`), and key config parameters.
3. **Execute & Save Raw Data:** Run the benchmark script and save raw CSV/JSON output under `data/runs/<YYYY-MM-DD>_<exp-id>/` (gitignored if large; summary committed).
4. **Log Results Honestly:** Append a structured entry to `docs/experiments.md` including both wins and observed failure modes / regressions.
5. **Update Plots/README Only After Verification:** Regenerate figures via `scripts/plot_benchmarks.py` and update the README benchmark table only once numbers are verified.
