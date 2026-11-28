# AGENTS.md — Scientific Human-in-the-Loop Engineering Rules

This repository (`sentinel-turret`) is built by a **human robotics engineer + AI coding agent** using strict scientific engineering discipline. Every agent operating in this workspace MUST follow these rules.

## 1. Design-Before-Code Gate
- Before implementing any new module, control law, sensor fusion step, or architectural change, propose **2–3 concrete options** with trade-offs (latency, memory, accuracy, hardware safety, failure modes) and wait for human sign-off.
- Record every major architectural decision in `docs/adr/NNN-<title>.md`.

## 2. 80/20 Core-Ownership Split
- **Human owns (write or step-by-step co-author with full walkthrough):**
  - `vision_cpp/` core math: Eigen Kalman filter predict/update, camera–LiDAR extrinsic projection, target association.
  - `firmware/` core control: discrete PID + anti-windup math, saturation & safety clamping, sampling loop timing.
  - `docs/experiments.md`: experiment hypotheses, ablations, and failure analysis.
- **Agent accelerates:** `CMakeLists.txt`, `Dockerfile`, `.github/workflows/`, CLI/config parsing, serial framing boilerplate, hardware-free test mocks, and benchmark plotting scripts.
- Never silently rewrite human-owned core math files without explaining the exact mathematical change and why.

## 3. Hypothesis-Driven Experiments (`docs/experiments.md`)
- Every optimization or algorithm change (e.g., FP32 $\to$ ONNX INT8, Kalman tuning, PID gain tuning, loop rate change) MUST log:
  1. **Hypothesis** (what should change and why)
  2. **Metric** (FPS, p50/p95 latency, tracking error, overshoot, settling time, confidence drift)
  3. **Measured Result** (exact numbers, hardware, commit hash)
  4. **Verdict & Failure Modes** (honest notes on what broke or regressed)

## 4. Hardware Safety Rules (Mandatory)
- **Dual Power Isolation:** Raspberry Pi 5 and `MG90S` servos run on **separate `5V/5A UBEC` regulators** with common GND and a `1000µF` decoupling capacitor on the servo rail.
- **Software Angle Clamps:** Every firmware update MUST enforce hard pan/tilt mechanical angle limits and safe boot/timeout homing so a runaway PID or lost serial link cannot stall or damage servos.

## 5. Seamless Windows Tower ↔ Mac Sync
- Never commit build directories (`build/`, `.pio/`, `.venv/`, `__pycache__/`, `*.onnx` weights > 10 MB).
- At **session start**, check `git status` and suggest `git pull --rebase` if behind remote.
- At **session end**, run unit tests, verify clean `git status`, and offer a structured commit + `git push` so Tower and Mac never drift.

## 6. Agent Collaboration Style
- **Communicate with Precision:** Skip filler, preambles, and generic praise. Lead directly with technical substance, trade-offs, and actionable steps.
- **Challenge Assumptions:** Surface edge cases, failure modes, hardware limits, and mathematical/physical intuition before implementing.
- **Reproducible & Cross-Platform:** Favor clean modular C++, Python, and LaTeX supporting macOS (MacBook Pro), Windows/Linux desktop, and Raspberry Pi 5.

