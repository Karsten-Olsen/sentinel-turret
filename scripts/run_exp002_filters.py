"""Reproducible ablation benchmark for EXP-002 (FYS4240 L7 & L11).

Compares causal online estimators on a 30 Hz noisy angular bearing trajectory
with a 0.40 s (12-frame) occlusion window:
  1. Raw bearing (zero-order hold during occlusion)
  2. Moving Average (N=5, causal)
  3. Alpha Filter (alpha=0.30, causal)
  4. Constant-Velocity Kalman Filter (exact equations matching vision_cpp Eigen KalmanFilter2D)
  5. Offline Zero-Phase Reference (forward-backward Butterworth filtfilt, non-causal)

Metrics: Overall RMS error (deg), Occlusion RMS error (deg), Phase lag (ms),
and Frame-to-frame smoothness jitter (deg/frame).
"""

from __future__ import annotations

import json
import math
from collections import deque
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]


class KalmanFilter2DPy:
    """Exact mirror of vision_cpp/src/kalman_filter.cpp for offline ablation & plotting."""

    def __init__(self, process_noise: float = 25.0, measurement_noise: float = 0.72) -> None:
        self.q = process_noise
        self.r = measurement_noise
        self.x = np.zeros(4, dtype=np.float64)
        self.P = np.eye(4, dtype=np.float64)
        self.initialized = False

    def reset(self, x: float, y: float) -> None:
        self.x = np.array([x, y, 0.0, 0.0], dtype=np.float64)
        self.P = np.diag([self.r, self.r, 10.0 * self.r + 1.0, 10.0 * self.r + 1.0])
        self.initialized = True

    def predict(self, dt: float) -> None:
        if not self.initialized or dt <= 0.0:
            return
        F = np.eye(4, dtype=np.float64)
        F[0, 2] = dt
        F[1, 3] = dt
        dt2, dt3, dt4 = dt * dt, dt**3, dt**4
        Q = np.zeros((4, 4), dtype=np.float64)
        Q[0, 0] = Q[1, 1] = 0.25 * dt4 * self.q
        Q[0, 2] = Q[2, 0] = Q[1, 3] = Q[3, 1] = 0.5 * dt3 * self.q
        Q[2, 2] = Q[3, 3] = dt2 * self.q
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q

    def update(self, meas_x: float, meas_y: float) -> None:
        if not self.initialized:
            self.reset(meas_x, meas_y)
            return
        H = np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]], dtype=np.float64)
        R = np.eye(2, dtype=np.float64) * self.r
        z = np.array([meas_x, meas_y], dtype=np.float64)
        y = z - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        I_KH = np.eye(4, dtype=np.float64) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T


def estimate_lag_ms(truth: np.ndarray, est: np.ndarray, dt: float) -> float:
    """Sub-sample lag in ms via cross-correlation peak (positive = est lags behind truth)."""
    a = truth - np.mean(truth)
    b = est - np.mean(est)
    max_shift = 15
    best_lag = 0
    best_corr = -1e18
    for shift in range(-max_shift, max_shift + 1):
        if shift >= 0:
            corr = float(np.dot(a[: len(a) - shift], b[shift:]))
        else:
            corr = float(np.dot(a[-shift:], b[: len(b) + shift]))
        if corr > best_corr:
            best_corr = corr
            best_lag = shift
    return round(best_lag * dt * 1000.0, 1)


def zero_phase_reference(signal: np.ndarray, fs_hz: float) -> np.ndarray:
    """Offline zero-phase low-pass reference (scipy.signal.filtfilt or symmetric fallback)."""
    try:
        from scipy.signal import butter, filtfilt

        b, a = butter(3, 2.5 / (0.5 * fs_hz), btype="low")
        return np.asarray(filtfilt(b, a, signal), dtype=np.float64)
    except ImportError:
        # Pure-NumPy symmetric forward-backward exponential filter (zero phase).
        alpha = 0.25
        fwd = np.empty_like(signal)
        fwd[0] = signal[0]
        for i in range(1, len(signal)):
            fwd[i] = alpha * signal[i] + (1.0 - alpha) * fwd[i - 1]
        bwd = np.empty_like(fwd)
        bwd[-1] = fwd[-1]
        for i in range(len(fwd) - 2, -1, -1):
            bwd[i] = alpha * fwd[i] + (1.0 - alpha) * bwd[i + 1]
        return bwd


def main() -> None:
    rng = np.random.default_rng(42)
    fs_hz = 30.0
    dt = 1.0 / fs_hz
    n = 300  # 10.0 seconds at 30 Hz
    t = np.arange(n) * dt

    # Realistic target walking smoothly across C922 FOV (+/- 15 deg)
    truth = 14.0 * np.sin(2.0 * math.pi * 0.22 * t) + 3.0 * np.sin(2.0 * math.pi * 0.55 * t)

    # Occlusion window: t in [4.20 s, 4.60 s] (12 frames = 0.40 s behind an obstacle)
    occ_mask = (t >= 4.20) & (t <= 4.60)
    visible = ~occ_mask

    # Detector noise: sigma = 0.85 deg (typical bbox jitter at 640x480)
    meas_raw = truth + rng.normal(0.0, 0.85, size=n)

    # 1. Raw (zero-order hold during occlusion)
    est_raw = np.empty(n)
    last_v = meas_raw[0]
    for i in range(n):
        if visible[i]:
            last_v = meas_raw[i]
        est_raw[i] = last_v

    # 2. Moving Average (N=5, causal)
    est_ma = np.empty(n)
    win: deque[float] = deque(maxlen=5)
    for i in range(n):
        if visible[i]:
            win.append(float(meas_raw[i]))
        est_ma[i] = sum(win) / len(win)

    # 3. Alpha Filter (alpha=0.30, causal)
    est_alpha = np.empty(n)
    alpha = 0.30
    cur_a = float(meas_raw[0])
    for i in range(n):
        if visible[i]:
            cur_a = alpha * float(meas_raw[i]) + (1.0 - alpha) * cur_a
        est_alpha[i] = cur_a

    # 4a. Under-tuned Kalman Filter (q=60 deg^2/s^4 — underestimates human turn acceleration)
    est_kf_lowq = np.empty(n)
    kf_low = KalmanFilter2DPy(process_noise=60.0, measurement_noise=0.85**2)
    kf_low.reset(float(meas_raw[0]), 0.0)
    est_kf_lowq[0] = kf_low.x[0]
    for i in range(1, n):
        kf_low.predict(dt)
        if visible[i]:
            kf_low.update(float(meas_raw[i]), 0.0)
        est_kf_lowq[i] = kf_low.x[0]

    # 4b. Physics-tuned Constant-Velocity Kalman Filter (q=4000 matches peak human accel ~63 deg/s^2)
    est_kf = np.empty(n)
    kf = KalmanFilter2DPy(process_noise=4000.0, measurement_noise=0.85**2)
    kf.reset(float(meas_raw[0]), 0.0)
    est_kf[0] = kf.x[0]
    for i in range(1, n):
        kf.predict(dt)
        if visible[i]:
            kf.update(float(meas_raw[i]), 0.0)
        est_kf[i] = kf.x[0]

    # 5. Offline Zero-Phase Reference (interpolated across occlusion + filtfilt)
    interp_meas = np.interp(t, t[visible], meas_raw[visible])
    est_filtfilt = zero_phase_reference(interp_meas, fs_hz)

    estimators = {
        "Raw\n(ZOH)": est_raw,
        "Moving Avg\n(N=5)": est_ma,
        "Alpha\n(a=0.30)": est_alpha,
        "KF Low-Q\n(q=60)": est_kf_lowq,
        "Eigen KF\n(q=4000)": est_kf,
        "Offline\nfiltfilt": est_filtfilt,
    }

    summary: dict[str, dict[str, float]] = {}
    print("=== EXP-002 Filter Ablation Results (30 Hz, sigma=0.85 deg, 0.40 s occlusion) ===")
    for name, est in estimators.items():
        err = est - truth
        rms_all = float(np.sqrt(np.mean(err**2)))
        rms_vis = float(np.sqrt(np.mean(err[visible] ** 2)))
        rms_occ = float(np.sqrt(np.mean(err[occ_mask] ** 2)))
        lag_ms = estimate_lag_ms(truth[visible], est[visible], dt)
        smooth_err = float(np.std(np.diff(est) - np.diff(truth)))
        key_clean = name.replace("\n", " ")
        summary[key_clean] = {
            "rms_all_deg": round(rms_all, 3),
            "rms_visible_deg": round(rms_vis, 3),
            "rms_occlusion_deg": round(rms_occ, 3),
            "phase_lag_ms": lag_ms,
            "jitter_deg_per_frame": round(smooth_err, 3),
        }
        print(
            f"  {key_clean:24s} | all={rms_all:.3f} deg | vis={rms_vis:.3f} deg | "
            f"occ={rms_occ:.3f} deg | lag={lag_ms:5.1f} ms | jitter={smooth_err:.3f}"
        )

    runs_dir = REPO_ROOT / "data" / "runs"
    runs_dir.mkdir(parents=True, exist_ok=True)
    (runs_dir / "exp002_results.json").write_text(json.dumps(summary, indent=2) + "\n")

    # Plot with object-oriented Matplotlib
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8.5, 6.2), dpi=150, height_ratios=[1.5, 1.0])

    # Top panel: zoom around occlusion window [3.0 s, 6.0 s]
    z = (t >= 3.0) & (t <= 6.0)
    ax1.axvspan(4.20, 4.60, color="#ef4444", alpha=0.14, label="Occlusion (0.40 s, 12 frames)")
    ax1.plot(t[z], truth[z], color="#0f172a", linewidth=2.2, label="Ground Truth")
    ax1.scatter(t[z & visible], meas_raw[z & visible], s=14, color="#94a3b8", alpha=0.7, label="Raw Noisy")
    ax1.plot(t[z], est_ma[z], color="#f59e0b", linewidth=1.5, linestyle="--", label="Moving Avg (N=5)")
    ax1.plot(t[z], est_alpha[z], color="#a855f7", linewidth=1.5, linestyle=":", label="Alpha (a=0.30)")
    ax1.plot(t[z], est_kf[z], color="#2563eb", linewidth=2.0, label="C++ Eigen Kalman (CV)")
    ax1.plot(t[z], est_filtfilt[z], color="#16a34a", linewidth=1.4, linestyle="-.", label="Offline filtfilt (ref)")
    ax1.set_title("EXP-002: Causal Filters vs. Eigen Kalman & Zero-Phase Reference Under Occlusion")
    ax1.set_xlabel("Time (s)")
    ax1.set_ylabel("Pan Bearing (deg)")
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="best", fontsize=8, ncol=2)

    # Bottom panel: grouped bar chart of Occlusion RMS & Overall RMS
    raw_labels = list(estimators.keys())
    clean_keys = [k.replace("\n", " ") for k in raw_labels]
    x_pos = np.arange(len(raw_labels))
    w_bar = 0.35
    all_vals = [summary[k]["rms_all_deg"] for k in clean_keys]
    occ_vals = [summary[k]["rms_occlusion_deg"] for k in clean_keys]
    ax2.bar(x_pos - w_bar / 2, all_vals, width=w_bar, label="Overall RMS (deg)", color="#2563eb")
    ax2.bar(x_pos + w_bar / 2, occ_vals, width=w_bar, label="Occlusion RMS (deg)", color="#ef4444")
    ax2.set_xticks(x_pos)
    ax2.set_xticklabels(raw_labels, fontsize=8.5)
    ax2.set_ylabel("RMS Angular Error (deg)")
    ax2.grid(True, axis="y", alpha=0.3)
    ax2.legend(loc="upper right", fontsize=8.5)

    fig.tight_layout()
    out_png = REPO_ROOT / "assets" / "exp002_filter_ablation.png"
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png)
    plt.close(fig)
    print(f"[plot] Saved -> {out_png}")


if __name__ == "__main__":
    main()
