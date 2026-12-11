"""Reproducible Hardware-in-the-Loop (HIL) runner for EXP-001 and EXP-005.

- EXP-001 (FYS4240 L12): Bang-Bang with Hysteresis vs. Discrete PID (+ 500 ms watchdog)
  step-response on calibrated angular error at 100 Hz.
- EXP-005 (FYS4240 L3-L6): ASCII CSV vs. Fixed-Size Packed Binary (CRC-8) serial framing
  at 115200 baud with Producer-Consumer DaqLogger drop tracking.

Run on Raspberry Pi 5 (or Windows Tower via --port COM3) connected to the ESP32-S3.
"""

from __future__ import annotations

import argparse
import json
import math
import random
import struct
import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
AI_SRC = REPO_ROOT / "ai_service" / "src"
if str(AI_SRC) not in sys.path:
    sys.path.insert(0, str(AI_SRC))

from sentinel_ai.daq_logger import DaqLogger, DaqSample

SYNC_0 = 0xAA
SYNC_1 = 0x55
MSG_CMD = 0x01
MSG_TLM = 0x02
TLM_PAYLOAD_LEN = 21
TLM_FRAME_LEN = 26
MODE_SAFE_HOME = 0
MODE_PID = 1
MODE_BANG_BANG = 2
STATUS_WATCHDOG_TRIPPED = 1 << 0


def crc8(data: bytes) -> int:
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if (c & 0x80) else (c << 1) & 0xFF
    return c


def encode_cmd_binary(seq: int, pan_err_rad: float, tilt_err_rad: float, mode: int) -> bytes:
    payload = struct.pack("<IffB", seq, pan_err_rad, tilt_err_rad, mode)
    header = bytes([SYNC_0, SYNC_1, MSG_CMD, len(payload)])
    return header + payload + bytes([crc8(header[2:] + payload)])


def decode_tlm_stream(buf: bytearray) -> list[tuple[int, float, float, float, float, int]]:
    frames: list[tuple[int, float, float, float, float, int]] = []
    i = 0
    n = len(buf)
    while i + TLM_FRAME_LEN <= n:
        if (
            buf[i] == SYNC_0
            and buf[i + 1] == SYNC_1
            and buf[i + 2] == MSG_TLM
            and buf[i + 3] == TLM_PAYLOAD_LEN
        ):
            if buf[i + 25] == crc8(bytes(buf[i + 2 : i + 25])):
                frames.append(struct.unpack("<IffffB", buf[i + 4 : i + 25]))
                i += TLM_FRAME_LEN
                continue
        i += 1
    del buf[:i]
    return frames


def resolve_port(requested: str) -> str:
    if requested != "auto":
        return requested
    by_id = Path("/dev/serial/by-id")
    if by_id.exists():
        for cand in sorted(by_id.glob("*1a86*")):
            return str(cand)
    for dev in ("/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyACM2"):
        if Path(dev).exists():
            return dev
    return "COM3"


def reset_mcu_home(ser: object) -> None:
    ser.write(b"HOME\n")  # type: ignore[attr-defined]
    time.sleep(0.25)
    ser.reset_input_buffer()  # type: ignore[attr-defined]


def set_pid_gains(ser: object, kp: float, ki: float, kd: float) -> None:
    ser.write(f"GAINS,{kp:.2f},{ki:.2f},{kd:.2f}\n".encode("ascii"))  # type: ignore[attr-defined]
    time.sleep(0.1)
    ser.reset_input_buffer()  # type: ignore[attr-defined]


def compute_step_metrics(
    times_s: list[float], pan_degs: list[float], start_deg: float, target_deg: float
) -> dict[str, float]:
    step_mag = abs(target_deg - start_deg)
    direction = -1.0 if target_deg < start_deg else 1.0
    progress = [direction * (p - start_deg) for p in pan_degs]

    t10 = next((t for t, pr in zip(times_s, progress) if pr >= 0.1 * step_mag), math.nan)
    t90 = next((t for t, pr in zip(times_s, progress) if pr >= 0.9 * step_mag), math.nan)
    rise_ms = (t90 - t10) * 1000.0 if (not math.isnan(t10) and not math.isnan(t90)) else math.nan

    peak_prog = max(progress) if progress else 0.0
    overshoot_pct = max(0.0, (peak_prog - step_mag) / step_mag * 100.0)

    # Settling time: last timestamp outside +/- 1.5 deg band around target.
    band_deg = 1.5
    settling_ms = times_s[-1] * 1000.0 if times_s else math.nan
    for idx in range(len(pan_degs) - 1, -1, -1):
        if abs(pan_degs[idx] - target_deg) > band_deg:
            settling_ms = times_s[min(idx + 1, len(times_s) - 1)] * 1000.0
            break

    # Steady-state RMS error over final 0.5 s of active tracking.
    tail_errs = [
        p - target_deg for t, p in zip(times_s, pan_degs) if t >= (times_s[-1] - 0.5)
    ]
    rms_deg = math.sqrt(sum(e * e for e in tail_errs) / max(1, len(tail_errs)))

    return {
        "rise_time_ms": round(rise_ms, 1),
        "overshoot_pct": round(overshoot_pct, 2),
        "settling_time_ms": round(settling_ms, 1),
        "steady_rms_deg": round(rms_deg, 3),
    }


def run_step_trial(
    ser: object,
    mode: int,
    label: str,
    target_pan_deg: float = 65.0,
    duration_s: float = 2.0,
    test_watchdog: bool = False,
) -> dict[str, object]:
    rng = random.Random(42)
    reset_mcu_home(ser)
    buf = bytearray()
    times_s: list[float] = []
    pan_degs: list[float] = []
    flags_list: list[int] = []

    t0 = time.monotonic()
    last_cmd_t = 0.0
    seq = 0
    cur_pan = 90.0
    cam_period_s = 1.0 / 30.0  # simulate 30 Hz camera bearing updates

    while True:
        elapsed = time.monotonic() - t0
        if elapsed >= duration_s:
            break
        if elapsed - last_cmd_t >= cam_period_s or seq == 0:
            last_cmd_t = elapsed
            seq += 1
            # Bearing error > 0 when target is to the right (target_pan < cur_pan since PAN_SIGN=-1).
            noise_deg = rng.gauss(0.0, 0.25)
            err_deg = (cur_pan - target_pan_deg) + noise_deg
            ser.write(encode_cmd_binary(seq, math.radians(err_deg), 0.0, mode))  # type: ignore[attr-defined]

        chunk = ser.read(ser.in_waiting or 1)  # type: ignore[attr-defined]
        if chunk:
            buf.extend(chunk)
            for ts_us, p_deg, _t_deg, _pe, _te, flg in decode_tlm_stream(buf):
                cur_pan = p_deg
                times_s.append(time.monotonic() - t0)
                pan_degs.append(p_deg)
                flags_list.append(flg)

    metrics = compute_step_metrics(times_s, pan_degs, start_deg=90.0, target_deg=target_pan_deg)
    wd_trip_ms: float | None = None
    wd_home_deg: float | None = None

    if test_watchdog:
        stop_t = time.monotonic()
        while time.monotonic() - stop_t < 1.2:
            chunk = ser.read(ser.in_waiting or 1)  # type: ignore[attr-defined]
            if chunk:
                buf.extend(chunk)
                for _ts, p_deg, _t_deg, _pe, _te, flg in decode_tlm_stream(buf):
                    now_rel = time.monotonic() - t0
                    times_s.append(now_rel)
                    pan_degs.append(p_deg)
                    flags_list.append(flg)
                    if (flg & STATUS_WATCHDOG_TRIPPED) and wd_trip_ms is None:
                        wd_trip_ms = round((time.monotonic() - stop_t) * 1000.0, 1)
                    wd_home_deg = round(p_deg, 2)

    reset_mcu_home(ser)
    return {
        "label": label,
        "mode": mode,
        "samples": len(times_s),
        "metrics": metrics,
        "watchdog_trip_ms": wd_trip_ms,
        "watchdog_final_pan_deg": wd_home_deg,
        "times_s": [round(t, 4) for t in times_s],
        "pan_degs": [round(p, 3) for p in pan_degs],
    }


def run_exp005_framing(ser: object, duration_s: float, out_dir: Path) -> dict[str, object]:
    results: dict[str, object] = {}

    for fmt in ("ascii", "binary"):
        reset_mcu_home(ser)
        daq_fmt = "csv" if fmt == "ascii" else "binary"
        daq_path = out_dir / f"exp005_{fmt}.{'csv' if daq_fmt == 'csv' else 'bin'}"
        logger = DaqLogger(daq_path, fmt=daq_fmt, queue_capacity=1024)
        logger.start()

        tx_bytes = 0
        rx_bytes = 0
        packets = 0
        parse_us: list[float] = []
        mcu_dts_ms: list[float] = []
        prev_ts_us: int | None = None
        buf = bytearray()
        ascii_buf = ""

        t0 = time.monotonic()
        last_cmd_t = 0.0
        seq = 0
        while time.monotonic() - t0 < duration_s:
            now = time.monotonic()
            if now - last_cmd_t >= 0.02 or seq == 0:  # 50 Hz host keepalive commands
                last_cmd_t = now
                seq += 1
                if fmt == "binary":
                    pkt = encode_cmd_binary(seq, 0.0, 0.0, MODE_PID)
                else:
                    pkt = f"C,{seq},0,0,{MODE_PID}\n".encode("ascii")
                ser.write(pkt)  # type: ignore[attr-defined]
                tx_bytes += len(pkt)

            chunk = ser.read(ser.in_waiting or 1)  # type: ignore[attr-defined]
            if not chunk:
                continue
            rx_bytes += len(chunk)

            if fmt == "binary":
                buf.extend(chunk)
                p_start = time.perf_counter_ns()
                decoded = decode_tlm_stream(buf)
                p_end = time.perf_counter_ns()
                if decoded:
                    per_pkt_us = (p_end - p_start) / (1000.0 * len(decoded))
                    for ts_us, pan_d, tilt_d, pe, te, flg in decoded:
                        packets += 1
                        parse_us.append(per_pkt_us)
                        if prev_ts_us is not None:
                            dt_ms = ((ts_us - prev_ts_us) & 0xFFFFFFFF) / 1000.0
                            if 0.5 < dt_ms < 50.0:
                                mcu_dts_ms.append(dt_ms)
                        prev_ts_us = ts_us
                        logger.push(DaqSample(ts_us, pan_d, tilt_d, pe, te, flg))
            else:
                ascii_buf += chunk.decode("ascii", errors="ignore")
                while "\n" in ascii_buf:
                    line, ascii_buf = ascii_buf.split("\n", 1)
                    if not line.startswith("T,"):
                        continue
                    p_start = time.perf_counter_ns()
                    parts = line.strip().split(",")
                    if len(parts) == 7:
                        ts_us = int(parts[1])
                        pan_d = int(parts[2]) / 100.0
                        tilt_d = int(parts[3]) / 100.0
                        pe = int(parts[4]) / 1000.0
                        te = int(parts[5]) / 1000.0
                        flg = int(parts[6])
                        p_end = time.perf_counter_ns()
                        packets += 1
                        parse_us.append((p_end - p_start) / 1000.0)
                        if prev_ts_us is not None:
                            dt_ms = ((ts_us - prev_ts_us) & 0xFFFFFFFF) / 1000.0
                            if 0.5 < dt_ms < 50.0:
                                mcu_dts_ms.append(dt_ms)
                        prev_ts_us = ts_us
                        logger.push(DaqSample(ts_us, pan_d, tilt_d, pe, te, flg))

        stats = logger.stop()
        reset_mcu_home(ser)

        parse_sorted = sorted(parse_us) or [0.0]
        dt_sorted = sorted(mcu_dts_ms) or [0.0]
        file_bytes = daq_path.stat().st_size if daq_path.exists() else 0

        results[fmt] = {
            "duration_s": duration_s,
            "packets": packets,
            "measured_hz": round(packets / duration_s, 2),
            "rx_bytes_per_pkt": round(rx_bytes / max(1, packets), 2),
            "tx_bytes_per_cmd": round(tx_bytes / max(1, seq), 2),
            "disk_bytes_per_sample": round(file_bytes / max(1, stats.written), 2),
            "parse_p50_us": round(parse_sorted[int(0.50 * (len(parse_sorted) - 1))], 2),
            "parse_p95_us": round(parse_sorted[int(0.95 * (len(parse_sorted) - 1))], 2),
            "mcu_dt_p50_ms": round(dt_sorted[int(0.50 * (len(dt_sorted) - 1))], 3),
            "mcu_dt_p95_ms": round(dt_sorted[int(0.95 * (len(dt_sorted) - 1))], 3),
            "daq_written": stats.written,
            "daq_dropped": stats.dropped,
        }

    return results


def save_plots(exp001: list[dict[str, object]], exp005: dict[str, object], assets_dir: Path) -> None:
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("[plot] matplotlib not installed; skipping PNG plots (JSON saved).")
        return

    assets_dir.mkdir(parents=True, exist_ok=True)

    # EXP-001 step response plot
    fig, ax = plt.subplots(figsize=(8.0, 4.5), dpi=150)
    for trial in exp001:
        ax.plot(trial["times_s"], trial["pan_degs"], label=str(trial["label"]), linewidth=1.8)
    ax.axhline(65.0, color="#16a34a", linestyle="--", linewidth=1.2, label="Target (65.0 deg)")
    ax.axhline(90.0, color="#64748b", linestyle=":", linewidth=1.0, label="HOME (90.0 deg)")
    ax.axvline(2.0, color="#dc2626", linestyle="--", linewidth=1.0, label="Host link cut (2.0 s)")
    ax.set_title("EXP-001: 100 Hz Closed-Loop Pan Step Response (+25 deg) & 500 ms Watchdog")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Pan Angle (deg)")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="best", fontsize=8.5)
    fig.tight_layout()
    fig.savefig(assets_dir / "exp001_step_response.png")
    plt.close(fig)

    # EXP-005 framing comparison plot
    fig, axes = plt.subplots(1, 2, figsize=(8.0, 3.8), dpi=150)
    labels = ["ASCII CSV", "Binary CRC-8"]
    a = exp005["ascii"]
    b = exp005["binary"]
    axes[0].bar(labels, [a["rx_bytes_per_pkt"], b["rx_bytes_per_pkt"]], color=["#f59e0b", "#2563eb"])
    axes[0].set_title("Wire Telemetry Size (Bytes / Packet)")
    axes[0].set_ylabel("Bytes")
    axes[0].grid(True, axis="y", alpha=0.3)

    axes[1].bar(labels, [a["disk_bytes_per_sample"], b["disk_bytes_per_sample"]], color=["#f59e0b", "#2563eb"])
    axes[1].set_title("DAQ Disk Storage (Bytes / Sample)")
    axes[1].set_ylabel("Bytes")
    axes[1].grid(True, axis="y", alpha=0.3)

    fig.suptitle("EXP-005: 115200 Baud Serial Framing & Producer-Consumer DAQ Overhead")
    fig.tight_layout()
    fig.savefig(assets_dir / "exp005_serial_framing.png")
    plt.close(fig)
    print(f"[plot] Saved plots to {assets_dir}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Run EXP-001 and EXP-005 HIL benchmarks")
    parser.add_argument("--port", default="auto", help="ESP32-S3 serial port or 'auto'")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--exp005-sec", type=float, default=5.0)
    args = parser.parse_args()

    import serial  # type: ignore[import-untyped]

    port = resolve_port(args.port)
    print(f"[hil] Opening ESP32-S3 on {port} @ {args.baud} baud")
    ser = serial.Serial(port, baudrate=args.baud, timeout=0.05)
    time.sleep(0.4)
    ser.reset_input_buffer()

    runs_dir = REPO_ROOT / "data" / "runs"
    runs_dir.mkdir(parents=True, exist_ok=True)

    try:
        print("\n=== Running EXP-001 (Bang-Bang vs. PID + Watchdog) ===")
        t_bb = run_step_trial(ser, MODE_BANG_BANG, "Bang-Bang (hysteresis)")

        set_pid_gains(ser, 220.0, 30.0, 0.0)
        t_pid_raw = run_step_trial(ser, MODE_PID, "PID Untuned (Kp=220, Ki=30, Kd=0)")

        set_pid_gains(ser, 140.0, 15.0, 8.0)
        t_pid_tuned = run_step_trial(
            ser, MODE_PID, "PID Tuned (Kp=140, Ki=15, Kd=8) + Watchdog", test_watchdog=True
        )

        exp001 = [t_bb, t_pid_raw, t_pid_tuned]
        for t in exp001:
            print(f"  {t['label']}: {t['metrics']} (wd_trip={t['watchdog_trip_ms']} ms)")

        print("\n=== Running EXP-005 (ASCII CSV vs. Binary CRC-8 @ 115200 baud) ===")
        exp005 = run_exp005_framing(ser, args.exp005_sec, runs_dir)
        for k, v in exp005.items():
            print(f"  {k:6s}: {v}")

        (runs_dir / "exp001_results.json").write_text(json.dumps(exp001, indent=2) + "\n")
        (runs_dir / "exp005_results.json").write_text(json.dumps(exp005, indent=2) + "\n")
        save_plots(exp001, exp005, REPO_ROOT / "assets")
    finally:
        reset_mcu_home(ser)
        ser.close()


if __name__ == "__main__":
    main()
