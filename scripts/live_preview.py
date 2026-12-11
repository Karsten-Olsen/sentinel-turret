"""Full-stack live MJPEG preview, Kalman + 100 Hz PID face tracker, and RANSAC LiDAR HUD.

Run on Raspberry Pi 5 and open http://turret.local:8000 from your Tower or Mac.
Wires together all 5 verified Sentinel-Turret modules:
  1. ONNX Runtime INT8 YuNet face detector + RuntimeMonitor drift guard (EXP-003)
  2. Calibrated Logitech C922 Brown-Conrady pinhole model (EXP-004)
  3. World-frame 2D Constant-Velocity Kalman filter with occlusion coasting (EXP-002)
  4. 1D RANSAC LiDAR sector depth fusion along live turret pan bearing (EXP-004)
  5. 100 Hz ESP32-S3 closed-loop PID / Bang-Bang over Packed Binary CRC-8 (EXP-001 & EXP-005)
"""

from __future__ import annotations

import argparse
import contextlib
import json
import math
import shutil
import subprocess
import sys
import threading
import time
import urllib.request
from collections.abc import Callable
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

# Allow running directly from repo root without editable install of sentinel_ai.
REPO_ROOT = Path(__file__).resolve().parents[1]
AI_SRC = REPO_ROOT / "ai_service" / "src"
if str(AI_SRC) not in sys.path:
    sys.path.insert(0, str(AI_SRC))

from sentinel_ai.monitor import RuntimeMonitor
from sentinel_ai.rplidar_a1 import LidarSample, RplidarReader, sector_median_distance_m
from sentinel_ai.tracker_pipeline import (
    MODE_BANG_BANG,
    MODE_PID,
    CameraIntrinsics,
    KalmanFilter2D,
    decode_tlm_stream,
    decode_yunet_ort,
    encode_cmd_binary,
    ransac_sector_depth_m,
)

HTML_PAGE = """<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="utf-8" />
  <title>Sentinel Turret — Full-Stack Live HUD</title>
  <style>
    body { font-family: system-ui, sans-serif; background: #0f172a; color: #e2e8f0; margin: 0; padding: 16px; }
    .wrap { max-width: 860px; margin: 0 auto; }
    h1 { font-size: 18px; margin: 0 0 12px; display: flex; justify-content: space-between; align-items: center; gap: 8px; flex-wrap: wrap; }
    .badge { font-size: 12px; background: #1e293b; border: 1px solid #334155; padding: 4px 10px; border-radius: 999px; }
    .badge.warn { background: #7f1d1d; border-color: #ef4444; color: #fecaca; }
    .badge.ok { background: #14532d; border-color: #22c55e; color: #bbf7d0; }
    img { width: 100%; border-radius: 8px; border: 1px solid #334155; background: #020617; display: block; }
    .controls { display: flex; flex-wrap: wrap; gap: 12px; align-items: center; margin-top: 10px;
                background: #1e293b; padding: 11px 13px; border-radius: 8px; border: 1px solid #334155; }
    button { background: #2563eb; color: #fff; border: none; padding: 8px 13px; border-radius: 6px;
             font-weight: 600; cursor: pointer; font-size: 13px; }
    button:hover { background: #1d4ed8; }
    button.track-on { background: #16a34a; }
    button.track-on:hover { background: #15803d; }
    button.danger { background: #b91c1c; }
    button.danger:hover { background: #991b1b; }
    select { background: #0f172a; color: #e2e8f0; border: 1px solid #475569; border-radius: 6px; padding: 6px 8px; font-size: 13px; }
    label { font-size: 13px; display: flex; align-items: center; gap: 6px; }
    .mono { font-family: ui-monospace, monospace; font-size: 12.5px; color: #93c5fd; }
    .legend { font-size: 12px; color: #94a3b8; margin-top: 8px; display: flex; gap: 16px; flex-wrap: wrap; }
  </style>
</head>
<body>
  <div class="wrap">
    <h1>
      <span>Sentinel Turret — Full-Stack Autonomous HUD</span>
      <span id="telemetry" class="badge mono">connecting...</span>
    </h1>
    <img src="/stream.mjpg" alt="Live camera stream" />
    <div class="legend">
      <span><b style="color:#facc15">Yellow box:</b> Raw AI face</span>
      <span><b style="color:#4ade80">Green ring + arrow:</b> Kalman prediction &amp; velocity</span>
      <span><b style="color:#38bdf8">Cyan tag:</b> 1D RANSAC LiDAR depth</span>
    </div>

    <div class="controls">
      <button id="trackBtn" type="button" onclick="toggleTrack()">Face Track: OFF</button>
      <label>
        MCU Control:
        <select id="ctrlMode" onchange="updateTrackCfg()">
          <option value="pid" selected>PID 100 Hz (Binary CRC-8)</option>
          <option value="bangbang">Bang-Bang 100 Hz (Hysteresis)</option>
        </select>
      </label>
      <label>
        <input id="kalmanOn" type="checkbox" checked onchange="updateTrackCfg()" />
        Kalman Filter
      </label>
      <label>
        <input id="flipPan" type="checkbox" onchange="updateTrackCfg()" />
        Flip Pan
      </label>
      <label>
        <input id="flipTilt" type="checkbox" onchange="updateTrackCfg()" />
        Flip Tilt
      </label>
      <button type="button" class="danger" onclick="testWatchdog()">Test Watchdog (500ms)</button>
      <span id="trackStatus" class="mono">Idle</span>
    </div>

    <div class="controls">
      <button type="button" onclick="homeServos()">HOME (90°, 90°)</button>
      <label>
        Pan (20°–160°):
        <input id="panSlider" type="range" min="20" max="160" step="1" value="90"
               oninput="onServoSlide()" onchange="sendServo(true)" />
        <span id="panVal" class="mono">90°</span>
      </label>
      <label>
        Tilt (40°–140°):
        <input id="tiltSlider" type="range" min="40" max="140" step="1" value="90"
               oninput="onServoSlide()" onchange="sendServo(true)" />
        <span id="tiltVal" class="mono">90°</span>
      </label>
      <span id="mcuStatus" class="mono">MCU: ...</span>
    </div>

    <div class="controls">
      <button type="button" onclick="captureFrame()">Capture Chessboard Frame</button>
      <span id="capCount" class="mono">Saved: 0</span>
      <label>
        Focus (0=far, 250=near):
        <input id="focusSlider" type="range" min="0" max="250" step="5" value="__FOCUS__"
               oninput="document.getElementById('focusVal').textContent=this.value"
               onchange="setFocus(this.value)" />
        <span id="focusVal" class="mono">__FOCUS__</span>
      </label>
      <span id="aiBadge" class="badge mono">AI: ...</span>
    </div>
  </div>
  <script>
    let lastServoSend = 0;
    let faceTrackOn = false;
    async function toggleTrack() {
      faceTrackOn = !faceTrackOn;
      await updateTrackCfg();
    }
    async function updateTrackCfg() {
      const fp = document.getElementById('flipPan').checked ? 1 : 0;
      const ft = document.getElementById('flipTilt').checked ? 1 : 0;
      const kf = document.getElementById('kalmanOn').checked ? 1 : 0;
      const mode = document.getElementById('ctrlMode').value;
      const en = faceTrackOn ? 1 : 0;
      const r = await fetch(
        `/track?enable=${en}&flip_pan=${fp}&flip_tilt=${ft}&kalman=${kf}&mode=${encodeURIComponent(mode)}`,
        { method: 'POST' }
      );
      const d = await r.json();
      syncTrackUi(d.face_track, d.face_locked, d.watchdog_tripped);
    }
    async function testWatchdog() {
      const r = await fetch('/watchdog_test', { method: 'POST' });
      const d = await r.json();
      document.getElementById('trackStatus').textContent = d.message;
    }
    function syncTrackUi(enabled, locked, wd) {
      faceTrackOn = enabled;
      const btn = document.getElementById('trackBtn');
      btn.textContent = enabled ? 'Face Track: ON' : 'Face Track: OFF';
      btn.className = enabled ? 'track-on' : '';
      if (wd) {
        document.getElementById('trackStatus').textContent = 'WATCHDOG TRIPPED -> HOMING';
      } else {
        document.getElementById('trackStatus').textContent =
          !enabled ? 'Idle' : (locked ? 'LOCKED (100Hz Binary)' : 'Searching...');
      }
    }
    function onServoSlide() {
      if (faceTrackOn) {
        faceTrackOn = false;
        updateTrackCfg();
      }
      document.getElementById('panVal').textContent = document.getElementById('panSlider').value + '°';
      document.getElementById('tiltVal').textContent = document.getElementById('tiltSlider').value + '°';
      sendServo(false);
    }
    async function sendServo(force) {
      const now = performance.now();
      if (!force && now - lastServoSend < 40) return;
      lastServoSend = now;
      const pan = document.getElementById('panSlider').value;
      const tilt = document.getElementById('tiltSlider').value;
      const r = await fetch(`/servo?pan=${encodeURIComponent(pan)}&tilt=${encodeURIComponent(tilt)}`, { method: 'POST' });
      const d = await r.json();
      document.getElementById('mcuStatus').textContent = d.connected ? `MCU: P${d.pan.toFixed(0)}° T${d.tilt.toFixed(0)}°` : 'MCU: disconnected';
    }
    async function homeServos() {
      if (faceTrackOn) {
        faceTrackOn = false;
        await updateTrackCfg();
      }
      document.getElementById('panSlider').value = 90;
      document.getElementById('tiltSlider').value = 90;
      document.getElementById('panVal').textContent = '90°';
      document.getElementById('tiltVal').textContent = '90°';
      const r = await fetch('/home', { method: 'POST' });
      const d = await r.json();
      document.getElementById('mcuStatus').textContent = d.connected ? 'MCU: HOME (90°, 90°)' : 'MCU: disconnected';
    }
    async function captureFrame() {
      const r = await fetch('/capture', { method: 'POST' });
      const d = await r.json();
      document.getElementById('capCount').textContent = 'Saved: ' + d.count + ' (' + d.file + ')';
    }
    async function setFocus(val) {
      await fetch('/focus?val=' + encodeURIComponent(val), { method: 'POST' });
    }
    async function pollStatus() {
      try {
        const r = await fetch('/status');
        const d = await r.json();
        const z = d.target_depth_m !== null
          ? `${d.target_depth_m.toFixed(2)} m (RANSAC)`
          : (d.lidar_front_m !== null ? `${d.lidar_front_m.toFixed(2)} m` : 'n/a');
        document.getElementById('telemetry').textContent =
          `FPS: ${d.fps.toFixed(1)} | AI: ${d.ai_p50_ms.toFixed(1)} ms | Z: ${z} (${d.lidar_pts_s} pts/s)`;
        document.getElementById('mcuStatus').textContent =
          d.mcu_connected ? `MCU: P${d.pan_deg.toFixed(1)}° T${d.tilt_deg.toFixed(1)}°` : 'MCU: disconnected';
        const aiEl = document.getElementById('aiBadge');
        aiEl.textContent = `${d.detector_name} | conf=${d.mean_conf.toFixed(2)}` + (d.drift_alert ? ' | DRIFT!' : '');
        aiEl.className = 'badge mono ' + (d.drift_alert ? 'warn' : 'ok');
        syncTrackUi(d.face_track, d.face_locked, d.watchdog_tripped);
        if (d.face_track || d.watchdog_tripped) {
          document.getElementById('panSlider').value = Math.round(d.pan_deg);
          document.getElementById('tiltSlider').value = Math.round(d.tilt_deg);
          document.getElementById('panVal').textContent = Math.round(d.pan_deg) + '°';
          document.getElementById('tiltVal').textContent = Math.round(d.tilt_deg) + '°';
        }
      } catch (_) {}
    }
    setInterval(pollStatus, 350);
    pollStatus();
  </script>
</body>
</html>
"""

PAN_MIN_DEG = 20.0
PAN_MAX_DEG = 160.0
TILT_MIN_DEG = 40.0
TILT_MAX_DEG = 140.0

# Verified hardware control signs (Dec 10 test):
#   Pan 90 -> 110 points left  => target right (+err_pan) decreases pan angle (-1.0)
#   Tilt 90 -> 110 looks down  => target down (+err_tilt) increases tilt angle (+1.0)
DEFAULT_PAN_SIGN = -1.0
DEFAULT_TILT_SIGN = 1.0

# Live PID gains for the integrating servo plant (zero Ki avoids deadband creep on MG90S).
LIVE_PID_KP = 175.0
LIVE_PID_KI = 0.0
LIVE_PID_KD = 10.0

YUNET_INT8_URL = (
    "https://github.com/opencv/opencv_zoo/raw/main/models/"
    "face_detection_yunet/face_detection_yunet_2023mar_int8.onnx"
)
YUNET_FP32_URL = (
    "https://github.com/opencv/opencv_zoo/raw/main/models/"
    "face_detection_yunet/face_detection_yunet_2023mar.onnx"
)


def apply_v4l2_controls(device: str, focus_absolute: int) -> None:
    """Lock C922 autofocus and dynamic framerate off using two separate ioctls."""
    if shutil.which("v4l2-ctl") is None:
        return
    for ctrl in (
        "focus_automatic_continuous=0,exposure_dynamic_framerate=0",
        f"focus_absolute={focus_absolute}",
    ):
        res = subprocess.run(
            ["v4l2-ctl", "-d", device, "-c", ctrl],
            check=False,
            capture_output=True,
            text=True,
        )
        if res.returncode != 0 and res.stderr.strip():
            print(f"[v4l2] {ctrl} -> {res.stderr.strip()}", file=sys.stderr)


def resolve_camera_device(requested: str) -> str:
    """Auto-detect USB webcam capture node even if /dev/video0 re-enumerates to /dev/video1."""
    if requested != "auto":
        return requested
    by_id = Path("/dev/v4l/by-id")
    if by_id.exists():
        for pattern in ("*C922*video-index0*", "*Logitech*video-index0*", "*video-index0*"):
            matches = sorted(by_id.glob(pattern))
            if matches:
                return str(matches[0].resolve())
    for dev in ("/dev/video0", "/dev/video1", "/dev/video2"):
        if Path(dev).exists():
            return dev
    return "/dev/video0"


def resolve_mcu_port(requested: str) -> str | None:
    """Auto-detect ESP32-S3 / Arduino serial device across ttyACM0/ttyACM1 re-enumerations."""
    if requested != "auto":
        return requested if Path(requested).exists() else None
    by_id = Path("/dev/serial/by-id")
    if by_id.exists():
        for candidate in sorted(by_id.glob("*1a86*")):
            return str(candidate)
    for dev in ("/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyACM2"):
        if Path(dev).exists():
            return dev
    return None


class PreviewState:
    def __init__(self, device: str, focus: int, save_dir: Path) -> None:
        self.device = device
        self.focus = focus
        self.save_dir = save_dir
        self.lock = threading.Lock()
        self.mcu_lock = threading.Lock()
        self.mcu_ser = None
        self._tlm_buf = bytearray()
        self._cmd_seq: int = 0

        self.pan_deg: float = 90.0
        self.tilt_deg: float = 90.0
        self.watchdog_tripped: bool = False
        self.watchdog_test_until: float = 0.0

        self.face_track: bool = False
        self.face_locked: bool = False
        self.use_kalman: bool = True
        self.ctrl_mode: str = "pid"  # "pid" or "bangbang"
        self.flip_pan: bool = False
        self.flip_tilt: bool = False

        self.detector_name: str = "init..."
        self.ai_p50_ms: float = 0.0
        self.mean_conf: float = 0.0
        self.drift_alert: bool = False

        self.raw_frame = None
        self.jpeg_bytes: bytes = b""
        self.fps: float = 0.0
        self.capture_count: int = 0

        self.lidar_front_m: float | None = None
        self.target_depth_m: float | None = None
        self.lidar_pts_s: int = 0
        self.lidar_samples: list[LidarSample] = []
        self.stop_event = threading.Event()

    def connect_mcu(self, port: str, baudrate: int = 115200) -> None:
        try:
            import serial  # type: ignore[import-untyped]

            ser = serial.Serial(port, baudrate=baudrate, timeout=0.05)
            time.sleep(0.3)
            ser.reset_input_buffer()
            ser.write(f"GAINS,{LIVE_PID_KP:.1f},{LIVE_PID_KI:.1f},{LIVE_PID_KD:.1f}\n".encode("ascii"))
            time.sleep(0.08)
            ser.reset_input_buffer()
            with self.mcu_lock:
                self.mcu_ser = ser
            print(
                f"[mcu] Connected to ESP32-S3 on {port} ({baudrate} baud, "
                f"PID Kp={LIVE_PID_KP} Ki={LIVE_PID_KI} Kd={LIVE_PID_KD})"
            )
        except (ImportError, OSError, RuntimeError) as exc:
            print(f"[mcu] Disabled ({exc})", file=sys.stderr)

    def _drain_telemetry_locked(self) -> None:
        if self.mcu_ser is None:
            return
        waiting = getattr(self.mcu_ser, "in_waiting", 0)
        if waiting > 0:
            chunk = self.mcu_ser.read(waiting)
            if chunk:
                self._tlm_buf.extend(chunk)
                if len(self._tlm_buf) > 2048:
                    del self._tlm_buf[:-512]
                frames = decode_tlm_stream(self._tlm_buf)
                if frames:
                    latest = frames[-1]
                    with self.lock:
                        self.pan_deg = latest.pan_deg
                        self.tilt_deg = latest.tilt_deg
                        self.watchdog_tripped = latest.watchdog_tripped

    def drain_mcu_telemetry(self) -> None:
        with self.mcu_lock:
            with contextlib.suppress(OSError):
                self._drain_telemetry_locked()

    def send_closed_loop(self, pan_err_rad: float, tilt_err_rad: float, mode: int) -> bool:
        """Send an 18-byte Packed Binary CRC-8 command and read back live MCU telemetry."""
        with self.mcu_lock:
            if self.mcu_ser is None:
                return False
            try:
                self._cmd_seq += 1
                pkt = encode_cmd_binary(self._cmd_seq, pan_err_rad, tilt_err_rad, mode)
                self.mcu_ser.write(pkt)
                self._drain_telemetry_locked()
                return True
            except OSError:
                return False

    def send_servo(self, pan_deg: float, tilt_deg: float) -> tuple[bool, float, float]:
        pan = max(PAN_MIN_DEG, min(PAN_MAX_DEG, pan_deg))
        tilt = max(TILT_MIN_DEG, min(TILT_MAX_DEG, tilt_deg))
        with self.mcu_lock:
            if self.mcu_ser is None:
                return False, pan, tilt
            try:
                self.mcu_ser.write(f"P{pan:.1f},T{tilt:.1f}\n".encode("ascii"))
                self._tlm_buf.clear()
                self.mcu_ser.reset_input_buffer()
            except OSError:
                return False, pan, tilt
        with self.lock:
            self.pan_deg = pan
            self.tilt_deg = tilt
            self.watchdog_tripped = False
        return True, pan, tilt

    def hold_manual_position(self) -> None:
        with self.lock:
            pan, tilt = self.pan_deg, self.tilt_deg
        self.send_servo(pan, tilt)

    def home_servos(self) -> bool:
        with self.mcu_lock:
            if self.mcu_ser is None:
                return False
            try:
                self.mcu_ser.write(b"HOME\n")
                self._tlm_buf.clear()
                self.mcu_ser.reset_input_buffer()
            except OSError:
                return False
        with self.lock:
            self.pan_deg = 90.0
            self.tilt_deg = 90.0
            self.watchdog_tripped = False
            self.watchdog_test_until = 0.0
        return True

    def close_mcu(self) -> None:
        with self.mcu_lock:
            if self.mcu_ser is not None:
                with contextlib.suppress(OSError):
                    self.mcu_ser.write(b"HOME\n")
                    time.sleep(0.05)
                try:
                    self.mcu_ser.close()
                finally:
                    self.mcu_ser = None


def _ensure_model(path: Path, url: str, label: str) -> Path | None:
    if path.exists():
        return path
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        print(f"[face] Downloading {label} -> {path}")
        urllib.request.urlretrieve(url, str(path))  # noqa: S310
        return path
    except OSError as exc:
        print(f"[face] Download failed for {label} ({exc})", file=sys.stderr)
        return None


def build_face_detector(
    model_dir: Path,
) -> tuple[str, Callable[[object], list[tuple[int, int, int, int, float]]] | None]:
    """Build the fastest available face detector: ORT INT8 (51 FPS) -> OpenCV YuNet FP32."""
    import cv2  # type: ignore[import-not-found]
    import numpy as np

    # 1. ONNX Runtime INT8 (EXP-003 winner: 19.3 ms / 51.2 FPS on Pi 5 ARM64)
    try:
        import onnxruntime as ort  # type: ignore[import-not-found]

        int8_path = _ensure_model(
            model_dir / "face_detection_yunet_2023mar_int8.onnx",
            YUNET_INT8_URL,
            "YuNet INT8 ONNX (98 KB)",
        )
        if int8_path is not None:
            opts = ort.SessionOptions()
            opts.intra_op_num_threads = 4
            opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
            sess = ort.InferenceSession(
                str(int8_path), sess_options=opts, providers=["CPUExecutionProvider"]
            )
            in_name = sess.get_inputs()[0].name
            canvas = np.zeros((640, 640, 3), dtype=np.uint8)

            def _detect_ort_int8(frame_bgr: object) -> list[tuple[int, int, int, int, float]]:
                h, w = frame_bgr.shape[:2]  # type: ignore[attr-defined]
                if w == 640 and h <= 640:
                    canvas[:h, :w] = frame_bgr
                    canvas[h:, :] = 0
                    sx, sy = 1.0, 1.0
                    inp = canvas
                else:
                    inp = cv2.resize(frame_bgr, (640, 640))
                    sx, sy = w / 640.0, h / 640.0
                tensor = np.ascontiguousarray(inp.transpose(2, 0, 1)[None, :, :, :], dtype=np.float32)
                outs = sess.run(None, {in_name: tensor})
                raw_dets = decode_yunet_ort(outs, input_w=640, input_h=640, score_thresh=0.55)
                return [
                    (round(x * sx), round(y * sy), round(bw * sx), round(bh * sy), sc)
                    for x, y, bw, bh, sc in raw_dets
                ]

            print("[face] Using ONNX Runtime INT8 YuNet (EXP-003 winner, 51 FPS on Pi 5)")
            return "ORT-INT8", _detect_ort_int8
    except (ImportError, RuntimeError, OSError) as exc:
        print(f"[face] ONNX Runtime INT8 unavailable ({exc}); falling back to OpenCV", file=sys.stderr)

    # 2. Fallback: OpenCV YuNet FP32 (27 FPS on Pi 5)
    if hasattr(cv2, "FaceDetectorYN"):
        fp32_path = _ensure_model(
            model_dir / "face_detection_yunet_2023mar.onnx",
            YUNET_FP32_URL,
            "YuNet FP32 ONNX (227 KB)",
        )
        if fp32_path is not None:
            yunet = cv2.FaceDetectorYN.create(str(fp32_path), "", (320, 240), 0.55, 0.3, 5000)

            def _detect_cv_fp32(frame_bgr: object) -> list[tuple[int, int, int, int, float]]:
                h, w = frame_bgr.shape[:2]  # type: ignore[attr-defined]
                small = cv2.resize(frame_bgr, (320, 240))
                yunet.setInputSize((320, 240))
                _, faces = yunet.detect(small)
                if faces is None:
                    return []
                sx, sy = w / 320.0, h / 240.0
                return [
                    (
                        round(float(r[0]) * sx),
                        round(float(r[1]) * sy),
                        round(float(r[2]) * sx),
                        round(float(r[3]) * sy),
                        float(r[14]),
                    )
                    for r in faces
                ]

            print("[face] Using OpenCV YuNet FP32 face detector")
            return "OpenCV-FP32", _detect_cv_fp32

    print("[face] No face detector available", file=sys.stderr)
    return "None", None


def camera_worker(state: PreviewState, width: int, height: int, fps: int) -> None:
    import cv2  # type: ignore[import-not-found]

    cap = cv2.VideoCapture(state.device, cv2.CAP_V4L2)
    if not cap.isOpened():
        cap = cv2.VideoCapture(state.device)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, fps)
    apply_v4l2_controls(state.device, state.focus)

    if not cap.isOpened():
        raise RuntimeError(f"Failed to open camera device: {state.device}")

    cam = CameraIntrinsics.from_json(REPO_ROOT / "config" / "camera_c922.json")
    det_name, detect_faces = build_face_detector(REPO_ROOT / "data" / "raw" / "models")
    with state.lock:
        state.detector_name = det_name

    monitor = RuntimeMonitor(window_size=60, min_confidence_threshold=0.45)
    kf = KalmanFilter2D(process_noise_q=4000.0, meas_noise_r=1.0)

    frame_times: list[float] = []
    controls_reapplied = False
    last_ts = time.monotonic()
    last_face_seen = 0.0
    last_bbox: tuple[int, int, int, int, float] | None = None
    was_tracking = False

    try:
        while not state.stop_event.is_set():
            ok, frame = cap.read()
            if not ok:
                time.sleep(0.02)
                continue
            if not controls_reapplied:
                with state.lock:
                    init_focus = state.focus
                apply_v4l2_controls(state.device, init_focus)
                controls_reapplied = True

            now = time.monotonic()
            dt = max(1e-3, min(0.15, now - last_ts))
            last_ts = now

            frame_times.append(now)
            frame_times = [t for t in frame_times if now - t <= 1.0]
            cur_fps = float(len(frame_times))

            overlay = frame.copy()
            h, w = overlay.shape[:2]
            _, _, cx, cy = cam.scaled(w, h)

            with state.lock:
                track_on = state.face_track
                use_kalman = state.use_kalman
                ctrl_mode_str = state.ctrl_mode
                flip_pan = state.flip_pan
                flip_tilt = state.flip_tilt
                cur_pan = state.pan_deg
                cur_tilt = state.tilt_deg
                wd_test_active = now < state.watchdog_test_until
                lidar_samples = list(state.lidar_samples)

            pan_sign = -DEFAULT_PAN_SIGN if flip_pan else DEFAULT_PAN_SIGN
            tilt_sign = -DEFAULT_TILT_SIGN if flip_tilt else DEFAULT_TILT_SIGN
            mcu_mode = MODE_PID if ctrl_mode_str == "pid" else MODE_BANG_BANG

            # Watchdog test: drop outgoing packets so ESP32-S3 500 ms watchdog trips & homes
            if wd_test_active:
                was_tracking = False
                kf.reset()
                last_bbox = None
                state.drain_mcu_telemetry()
                cv2.putText(
                    overlay,
                    "WATCHDOG TEST: HEARTBEAT DROPPED -> ESP32-S3 HOMING",
                    (10, h - 18),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (0, 80, 255),
                    2,
                    cv2.LINE_AA,
                )
            elif track_on and detect_faces is not None:
                was_tracking = True
                t_det0 = time.perf_counter()
                faces = detect_faces(frame)
                det_ms = (time.perf_counter() - t_det0) * 1000.0

                if faces:
                    best = max(faces, key=lambda r: r[2] * r[3])
                    last_bbox = best
                    last_face_seen = now
                    monitor.record(det_ms, best[4])
                else:
                    monitor.record(det_ms, 0.0)

                snap = monitor.snapshot()
                with state.lock:
                    state.ai_p50_ms = snap.p50_ms
                    state.mean_conf = snap.mean_confidence
                    state.drift_alert = snap.drift_alert

                # Predict Kalman state forward every frame
                if kf.initialized:
                    kf.predict(dt)

                age_s = now - last_face_seen
                fresh_det = faces and last_bbox is not None
                coasting = (not fresh_det) and (last_bbox is not None) and (age_s < 0.35) and kf.initialized

                if fresh_det and last_bbox is not None:
                    bx, by, bw, bh, conf = last_bbox
                    u_raw = bx + 0.5 * bw
                    v_raw = by + 0.45 * bh
                    raw_pan_err_rad, raw_tilt_err_rad = cam.pixel_to_bearing_rad(u_raw, v_raw, w, h)
                    raw_pan_err_deg = math.degrees(raw_pan_err_rad)
                    raw_tilt_err_deg = math.degrees(raw_tilt_err_rad)

                    # World-frame target servo angle (decouples turret rotation from target speed)
                    world_pan_meas = cur_pan + pan_sign * raw_pan_err_deg
                    world_tilt_meas = cur_tilt + tilt_sign * raw_tilt_err_deg
                    kf_pan_deg, kf_tilt_deg = kf.update(world_pan_meas, world_tilt_meas)

                    if use_kalman:
                        cmd_pan_err_deg = pan_sign * (kf_pan_deg - cur_pan)
                        cmd_tilt_err_deg = tilt_sign * (kf_tilt_deg - cur_tilt)
                    else:
                        cmd_pan_err_deg = raw_pan_err_deg
                        cmd_tilt_err_deg = raw_tilt_err_deg

                    # Draw raw detection box (yellow)
                    cv2.rectangle(overlay, (bx, by), (bx + bw, by + bh), (0, 220, 255), 2)
                elif coasting:
                    kf_pan_deg, kf_tilt_deg = float(kf.x[0]), float(kf.x[1])
                    cmd_pan_err_deg = pan_sign * (kf_pan_deg - cur_pan)
                    cmd_tilt_err_deg = tilt_sign * (kf_tilt_deg - cur_tilt)
                    conf = 0.0
                else:
                    kf.reset()
                    cmd_pan_err_deg = 0.0
                    cmd_tilt_err_deg = 0.0
                    conf = 0.0

                locked = bool(fresh_det or coasting)
                with state.lock:
                    state.face_locked = locked

                if locked:
                    # 1D RANSAC LiDAR depth along the target's real-world bearing
                    target_lidar_deg = (90.0 - cur_pan + cmd_pan_err_deg) % 360.0
                    ransac = ransac_sector_depth_m(lidar_samples, center_deg=target_lidar_deg, half_width_deg=8.0)
                    with state.lock:
                        state.target_depth_m = ransac.depth_m if ransac is not None else None

                    # Draw Kalman target ring & velocity vector (green)
                    u_kf, v_kf = cam.bearing_rad_to_pixel(
                        math.radians(cmd_pan_err_deg), math.radians(cmd_tilt_err_deg), w, h
                    )
                    pt_kf = (round(max(0, min(w - 1, u_kf))), round(max(0, min(h - 1, v_kf))))
                    cv2.circle(overlay, pt_kf, 9, (60, 255, 100), 2, cv2.LINE_AA)
                    cv2.line(overlay, (round(cx), round(cy)), pt_kf, (60, 255, 100), 1, cv2.LINE_AA)

                    vx_deg, vy_deg = kf.velocity_deg_s
                    if use_kalman and (abs(vx_deg) > 1.5 or abs(vy_deg) > 1.5):
                        # Draw 0.25s predicted motion arrow
                        u_vel = pt_kf[0] + round(pan_sign * vx_deg * 1.4)
                        v_vel = pt_kf[1] + round(tilt_sign * vy_deg * 1.4)
                        cv2.arrowedLine(
                            overlay,
                            pt_kf,
                            (max(0, min(w - 1, u_vel)), max(0, min(h - 1, v_vel))),
                            (60, 255, 100),
                            2,
                            tipLength=0.3,
                        )

                    # Tag with confidence + RANSAC depth
                    tag = "COASTING (KF)" if coasting else f"FACE {conf:.2f}"
                    if ransac is not None:
                        tag += f" | Z={ransac.depth_m:.2f}m ({ransac.inliers}/{ransac.total})"
                    tag_x = max(6, min(w - 220, pt_kf[0] - 50))
                    tag_y = max(44, pt_kf[1] - 16)
                    cv2.putText(
                        overlay, tag, (tag_x, tag_y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 230, 80), 2, cv2.LINE_AA
                    )

                    # Apply small deadband (0.7 deg) so MG90S stays silent when dead-center
                    send_pan_rad = 0.0 if abs(cmd_pan_err_deg) < 0.7 else math.radians(cmd_pan_err_deg)
                    send_tilt_rad = 0.0 if abs(cmd_tilt_err_deg) < 0.7 else math.radians(cmd_tilt_err_deg)
                    if flip_pan:
                        send_pan_rad = -send_pan_rad
                    if flip_tilt:
                        send_tilt_rad = -send_tilt_rad
                    state.send_closed_loop(send_pan_rad, send_tilt_rad, mcu_mode)
                else:
                    with state.lock:
                        state.target_depth_m = None
                    # Keep heartbeat alive with zero error so turret holds steady while searching
                    state.send_closed_loop(0.0, 0.0, mcu_mode)
            else:
                if was_tracking:
                    was_tracking = False
                    kf.reset()
                    last_bbox = None
                    with state.lock:
                        state.face_locked = False
                        state.target_depth_m = None
                    state.hold_manual_position()

            # Center calibrated optical crosshair
            cv2.drawMarker(
                overlay,
                (round(cx), round(cy)),
                (0, 255, 0),
                markerType=cv2.MARKER_CROSS,
                markerSize=22,
                thickness=1,
            )
            with state.lock:
                front_m = state.lidar_front_m
                tgt_m = state.target_depth_m
                p_deg = state.pan_deg
                t_deg = state.tilt_deg
                wd_flag = state.watchdog_tripped
                p50_ms = state.ai_p50_ms

            z_val = tgt_m if tgt_m is not None else front_m
            z_txt = f"{z_val:.2f}m" if z_val is not None else "n/a"
            mode_txt = (
                f"{ctrl_mode_str.upper()}+{'KF' if use_kalman else 'RAW'}"
                if track_on
                else "MANUAL"
            )
            hud = (
                f"{cur_fps:.0f}fps | {det_name} {p50_ms:.1f}ms | "
                f"{mode_txt} | P{p_deg:.0f} T{t_deg:.0f} | Z={z_txt}"
            )
            cv2.putText(
                overlay, hud, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 255, 0), 1, cv2.LINE_AA
            )
            if wd_flag:
                cv2.putText(
                    overlay,
                    "WATCHDOG TRIPPED - SAFE HOMING",
                    (10, 48),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.58,
                    (0, 80, 255),
                    2,
                    cv2.LINE_AA,
                )

            encoded_ok, buf = cv2.imencode(".jpg", overlay, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            if encoded_ok:
                with state.lock:
                    state.raw_frame = frame
                    state.jpeg_bytes = buf.tobytes()
                    state.fps = cur_fps
    finally:
        cap.release()


def lidar_worker(state: PreviewState, port: str) -> None:
    try:
        reader = RplidarReader(port)
        reader.open()
    except (ImportError, OSError, RuntimeError) as exc:
        print(f"[lidar] Disabled ({exc})", file=sys.stderr)
        return

    print(f"[lidar] Streaming RPLIDAR A1 on {port}")
    window_start = time.monotonic()
    pts = 0
    try:
        while not state.stop_event.is_set():
            sample = reader.read_sample()
            if sample is None:
                continue
            pts += 1
            now = time.monotonic()
            if now - window_start >= 0.25:
                recent = reader.recent_samples()
                front = sector_median_distance_m(recent, center_deg=0.0)
                with state.lock:
                    state.lidar_samples = recent
                    state.lidar_front_m = front
                    state.lidar_pts_s = int(pts / (now - window_start))
                pts = 0
                window_start = now
    finally:
        reader.close()


def make_handler(state: PreviewState) -> type[BaseHTTPRequestHandler]:
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: object) -> None:
            return

        def _send_json(self, payload: dict[str, object]) -> None:
            body = json.dumps(payload).encode("utf-8")
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:
            parsed = urlparse(self.path)
            if parsed.path == "/":
                body = HTML_PAGE.replace("__FOCUS__", str(state.focus)).encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            if parsed.path == "/status":
                with state.lock:
                    payload: dict[str, object] = {
                        "fps": state.fps,
                        "focus": state.focus,
                        "captures": state.capture_count,
                        "lidar_front_m": state.lidar_front_m,
                        "target_depth_m": state.target_depth_m,
                        "lidar_pts_s": state.lidar_pts_s,
                        "mcu_connected": state.mcu_ser is not None,
                        "pan_deg": state.pan_deg,
                        "tilt_deg": state.tilt_deg,
                        "face_track": state.face_track,
                        "face_locked": state.face_locked,
                        "watchdog_tripped": state.watchdog_tripped,
                        "detector_name": state.detector_name,
                        "ai_p50_ms": state.ai_p50_ms,
                        "mean_conf": state.mean_conf,
                        "drift_alert": state.drift_alert,
                    }
                self._send_json(payload)
                return

            if parsed.path == "/stream.mjpg":
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                try:
                    while not state.stop_event.is_set():
                        with state.lock:
                            jpg = state.jpeg_bytes
                        if not jpg:
                            time.sleep(0.03)
                            continue
                        self.wfile.write(
                            b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                            + str(len(jpg)).encode("ascii")
                            + b"\r\n\r\n"
                            + jpg
                            + b"\r\n"
                        )
                        time.sleep(0.033)
                except (BrokenPipeError, ConnectionResetError):
                    return
                return

            self.send_error(HTTPStatus.NOT_FOUND)

        def do_POST(self) -> None:
            parsed = urlparse(self.path)
            if parsed.path == "/capture":
                import cv2  # type: ignore[import-not-found]

                with state.lock:
                    frame = None if state.raw_frame is None else state.raw_frame.copy()
                if frame is None:
                    self.send_error(HTTPStatus.SERVICE_UNAVAILABLE, "No frame yet")
                    return
                state.save_dir.mkdir(parents=True, exist_ok=True)
                with state.lock:
                    state.capture_count += 1
                    idx = state.capture_count
                fname = f"calib_{idx:03d}_focus{state.focus}.png"
                cv2.imwrite(str(state.save_dir / fname), frame)
                self._send_json({"count": idx, "file": fname})
                return

            if parsed.path == "/focus":
                qs = parse_qs(parsed.query)
                val = max(0, min(250, int(qs.get("val", [str(state.focus)])[0])))
                apply_v4l2_controls(state.device, val)
                with state.lock:
                    state.focus = val
                self._send_json({"focus": val})
                return

            if parsed.path == "/servo":
                qs = parse_qs(parsed.query)
                pan_req = float(qs.get("pan", [str(state.pan_deg)])[0])
                tilt_req = float(qs.get("tilt", [str(state.tilt_deg)])[0])
                with state.lock:
                    state.watchdog_test_until = 0.0
                ok, pan, tilt = state.send_servo(pan_req, tilt_req)
                self._send_json({"connected": ok, "pan": pan, "tilt": tilt})
                return

            if parsed.path == "/home":
                with state.lock:
                    state.face_track = False
                    state.face_locked = False
                    state.watchdog_test_until = 0.0
                ok = state.home_servos()
                self._send_json({"connected": ok, "pan": 90.0, "tilt": 90.0})
                return

            if parsed.path == "/track":
                qs = parse_qs(parsed.query)
                en = qs.get("enable", ["0"])[0] == "1"
                fp = qs.get("flip_pan", ["0"])[0] == "1"
                ft = qs.get("flip_tilt", ["0"])[0] == "1"
                kf = qs.get("kalman", ["1"])[0] == "1"
                mode = qs.get("mode", ["pid"])[0]
                if mode not in ("pid", "bangbang"):
                    mode = "pid"
                with state.lock:
                    state.face_track = en
                    state.flip_pan = fp
                    state.flip_tilt = ft
                    state.use_kalman = kf
                    state.ctrl_mode = mode
                    state.watchdog_test_until = 0.0
                    if not en:
                        state.face_locked = False
                    locked = state.face_locked
                    wd = state.watchdog_tripped
                self._send_json({"face_track": en, "face_locked": locked, "watchdog_tripped": wd})
                return

            if parsed.path == "/watchdog_test":
                # Ensure MCU is in closed-loop mode first, then pause packets for 2.5s
                state.send_closed_loop(0.0, 0.0, MODE_PID)
                with state.lock:
                    state.face_track = False
                    state.face_locked = False
                    state.watchdog_test_until = time.monotonic() + 2.5
                self._send_json({"message": "Heartbeat dropped — watching 500ms watchdog..."})
                return

            self.send_error(HTTPStatus.NOT_FOUND)

    return Handler


def main() -> None:
    parser = argparse.ArgumentParser(description="Sentinel Turret Full-Stack Live HUD")
    parser.add_argument(
        "--device",
        default="auto",
        help="V4L2 camera device ('auto' checks /dev/v4l/by-id and /dev/video0..2)",
    )
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--focus", type=int, default=0, help="Locked C922 focus_absolute (0-250)")
    parser.add_argument("--lidar-port", default="/dev/ttyUSB0", help="RPLIDAR A1 serial device")
    parser.add_argument("--no-lidar", action="store_true", help="Disable RPLIDAR A1 reader")
    parser.add_argument(
        "--mcu-port",
        default="auto",
        help="ESP32-S3 / Uno serial device ('auto' checks /dev/serial/by-id and /dev/ttyACM*)",
    )
    parser.add_argument("--no-mcu", action="store_true", help="Disable MCU servo control")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument(
        "--save-dir",
        type=Path,
        default=REPO_ROOT / "data" / "raw" / "calibration",
        help="Directory for raw chessboard PNG captures",
    )
    args = parser.parse_args()

    cam_dev = resolve_camera_device(args.device)
    print(f"[cam] Using V4L2 camera device: {cam_dev}")
    state = PreviewState(device=cam_dev, focus=args.focus, save_dir=args.save_dir)
    if not args.no_mcu:
        mcu_port = resolve_mcu_port(args.mcu_port)
        if mcu_port is not None:
            state.connect_mcu(mcu_port)
        else:
            print("[mcu] No MCU serial device found", file=sys.stderr)

    cam_t = threading.Thread(
        target=camera_worker, args=(state, args.width, args.height, args.fps), daemon=True
    )
    cam_t.start()

    lidar_t: threading.Thread | None = None
    if not args.no_lidar and Path(args.lidar_port).exists():
        lidar_t = threading.Thread(target=lidar_worker, args=(state, args.lidar_port), daemon=True)
        lidar_t.start()

    server = ThreadingHTTPServer((args.host, args.port), make_handler(state))
    print(f"Live full-stack HUD ready -> http://turret.local:{args.port}/  (Ctrl+C to stop)")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nStopping preview...")
    finally:
        state.stop_event.set()
        server.server_close()
        cam_t.join(timeout=2.0)
        if lidar_t is not None:
            lidar_t.join(timeout=2.0)
        state.close_mcu()


if __name__ == "__main__":
    main()
