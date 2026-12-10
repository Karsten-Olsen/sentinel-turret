"""Headless MJPEG camera preview, focus calibration, and RPLIDAR A1 HUD server.

Run on Raspberry Pi 5 and open http://turret.local:8000 from your Tower or Mac.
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

from sentinel_ai.rplidar_a1 import RplidarReader, sector_median_distance_m

HTML_PAGE = """<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="utf-8" />
  <title>Sentinel Turret — Live Sensor Preview</title>
  <style>
    body { font-family: system-ui, sans-serif; background: #0f172a; color: #e2e8f0; margin: 0; padding: 16px; }
    .wrap { max-width: 820px; margin: 0 auto; }
    h1 { font-size: 18px; margin: 0 0 12px; display: flex; justify-content: space-between; align-items: center; }
    .badge { font-size: 12px; background: #1e293b; border: 1px solid #334155; padding: 4px 10px; border-radius: 999px; }
    img { width: 100%; border-radius: 8px; border: 1px solid #334155; background: #020617; display: block; }
    .controls { display: flex; flex-wrap: wrap; gap: 12px; align-items: center; margin-top: 12px;
                background: #1e293b; padding: 12px; border-radius: 8px; border: 1px solid #334155; }
    button { background: #2563eb; color: #fff; border: none; padding: 8px 14px; border-radius: 6px;
             font-weight: 600; cursor: pointer; }
    button:hover { background: #1d4ed8; }
    button.track-on { background: #16a34a; }
    button.track-on:hover { background: #15803d; }
    label { font-size: 13px; display: flex; align-items: center; gap: 8px; }
    .mono { font-family: ui-monospace, monospace; font-size: 13px; color: #93c5fd; }
  </style>
</head>
<body>
  <div class="wrap">
    <h1>
      <span>Sentinel Turret — Live Preview</span>
      <span id="telemetry" class="badge mono">connecting...</span>
    </h1>
    <img src="/stream.mjpg" alt="Live camera stream" />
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
      <button id="trackBtn" type="button" onclick="toggleTrack()">Face Track: OFF</button>
      <label>
        <input id="flipPan" type="checkbox" onchange="updateTrackCfg()" />
        Flip Pan
      </label>
      <label>
        <input id="flipTilt" type="checkbox" onchange="updateTrackCfg()" />
        Flip Tilt
      </label>
      <span id="trackStatus" class="mono">Idle</span>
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
      const en = faceTrackOn ? 1 : 0;
      const r = await fetch(`/track?enable=${en}&flip_pan=${fp}&flip_tilt=${ft}`, { method: 'POST' });
      const d = await r.json();
      syncTrackUi(d.face_track, d.face_locked);
    }
    function syncTrackUi(enabled, locked) {
      faceTrackOn = enabled;
      const btn = document.getElementById('trackBtn');
      btn.textContent = enabled ? 'Face Track: ON' : 'Face Track: OFF';
      btn.className = enabled ? 'track-on' : '';
      document.getElementById('trackStatus').textContent =
        !enabled ? 'Idle' : (locked ? 'FACE LOCKED' : 'Searching for face...');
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
        const z = d.lidar_front_m !== null ? d.lidar_front_m.toFixed(2) + ' m' : 'n/a';
        document.getElementById('telemetry').textContent =
          `FPS: ${d.fps.toFixed(1)} | Focus: ${d.focus} | LiDAR front: ${z} (${d.lidar_pts_s} pts/s)`;
        document.getElementById('mcuStatus').textContent =
          d.mcu_connected ? `MCU: P${d.pan_deg.toFixed(0)}° T${d.tilt_deg.toFixed(0)}°` : 'MCU: disconnected';
        syncTrackUi(d.face_track, d.face_locked);
        if (d.face_track) {
          document.getElementById('panSlider').value = Math.round(d.pan_deg);
          document.getElementById('tiltSlider').value = Math.round(d.tilt_deg);
          document.getElementById('panVal').textContent = Math.round(d.pan_deg) + '°';
          document.getElementById('tiltVal').textContent = Math.round(d.tilt_deg) + '°';
        }
      } catch (_) {}
    }
    setInterval(pollStatus, 500);
    pollStatus();
  </script>
</body>
</html>
"""


def apply_v4l2_controls(device: str, focus_absolute: int) -> None:
    """Lock C922 autofocus and dynamic framerate off using two separate ioctls.

    UVC webcams (such as Logitech C922) keep `focus_absolute` inactive until
    `focus_automatic_continuous=0` completes, so the two commands must be split.
    """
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


PAN_MIN_DEG = 20.0
PAN_MAX_DEG = 160.0
TILT_MIN_DEG = 40.0
TILT_MAX_DEG = 140.0

# Calibrated Logitech C922 intrinsics at 640x480 (0.1567 px RMS).
C922_FX_640 = 702.58
C922_FY_640 = 702.15
C922_CX_640 = 310.65
C922_CY_640 = 236.88

# Verified turret control signs:
#   Pan 90 -> 110 points left  => target right (+err_pan) decreases pan angle (-1.0)
#   Tilt 90 -> 110 looks down  => target down (+err_tilt) increases tilt angle (+1.0)
DEFAULT_PAN_SIGN = -1.0
DEFAULT_TILT_SIGN = 1.0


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
        self.pan_deg: float = 90.0
        self.tilt_deg: float = 90.0
        self.face_track: bool = False
        self.face_locked: bool = False
        self.flip_pan: bool = False
        self.flip_tilt: bool = False
        self.raw_frame = None
        self.jpeg_bytes: bytes = b""
        self.fps: float = 0.0
        self.capture_count: int = 0
        self.lidar_front_m: float | None = None
        self.lidar_pts_s: int = 0
        self.stop_event = threading.Event()

    def connect_mcu(self, port: str, baudrate: int = 115200) -> None:
        try:
            import serial  # type: ignore[import-untyped]

            ser = serial.Serial(port, baudrate=baudrate, timeout=0.2)
            time.sleep(0.3)
            ser.reset_input_buffer()
            with self.mcu_lock:
                self.mcu_ser = ser
            print(f"[mcu] Connected to ESP32-S3 on {port} ({baudrate} baud)")
        except (ImportError, OSError, RuntimeError) as exc:
            print(f"[mcu] Disabled ({exc})", file=sys.stderr)

    def send_servo(self, pan_deg: float, tilt_deg: float) -> tuple[bool, float, float]:
        pan = max(PAN_MIN_DEG, min(PAN_MAX_DEG, pan_deg))
        tilt = max(TILT_MIN_DEG, min(TILT_MAX_DEG, tilt_deg))
        with self.mcu_lock:
            if self.mcu_ser is None:
                return False, pan, tilt
            try:
                self.mcu_ser.write(f"P{pan:.1f},T{tilt:.1f}\n".encode("ascii"))
                self.mcu_ser.reset_input_buffer()
            except OSError:
                return False, pan, tilt
        with self.lock:
            self.pan_deg = pan
            self.tilt_deg = tilt
        return True, pan, tilt

    def home_servos(self) -> bool:
        with self.mcu_lock:
            if self.mcu_ser is None:
                return False
            try:
                self.mcu_ser.write(b"HOME\n")
                self.mcu_ser.reset_input_buffer()
            except OSError:
                return False
        with self.lock:
            self.pan_deg = 90.0
            self.tilt_deg = 90.0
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


YUNET_URL = (
    "https://github.com/opencv/opencv_zoo/raw/main/models/"
    "face_detection_yunet/face_detection_yunet_2023mar.onnx"
)
ULTRAFACE_URL = (
    "https://github.com/Linzaer/Ultra-Light-Fast-Generic-Face-Detector-1MB/"
    "raw/master/models/onnx/version-RFB-320.onnx"
)


def build_face_detector(
    det_w: int, det_h: int, model_dir: Path
) -> Callable[[object], list[tuple[int, int, int, int]]] | None:
    """Build a fast face detector across OpenCV 5 (FaceDetectorYN / cv2.dnn) and OpenCV 4."""
    import cv2  # type: ignore[import-not-found]
    import numpy as np  # type: ignore[import-not-found]

    # 1. OpenCV YuNet (FaceDetectorYN)
    if hasattr(cv2, "FaceDetectorYN"):
        onnx_path = model_dir / "face_detection_yunet_2023mar.onnx"
        if not onnx_path.exists():
            try:
                onnx_path.parent.mkdir(parents=True, exist_ok=True)
                print(f"[face] Downloading YuNet ONNX (227 KB) -> {onnx_path}")
                urllib.request.urlretrieve(YUNET_URL, str(onnx_path))  # noqa: S310
            except OSError as exc:
                print(f"[face] YuNet download failed ({exc})", file=sys.stderr)
        if onnx_path.exists():
            try:
                yunet = cv2.FaceDetectorYN.create(
                    str(onnx_path), "", (det_w, det_h), 0.55, 0.3, 5000
                )

                def _detect_yunet(small_bgr: object) -> list[tuple[int, int, int, int]]:
                    yunet.setInputSize((det_w, det_h))
                    _, faces = yunet.detect(small_bgr)
                    if faces is None:
                        return []
                    return [
                        (int(row[0]), int(row[1]), int(row[2]), int(row[3])) for row in faces
                    ]

                print("[face] Using OpenCV YuNet ONNX face detector")
                return _detect_yunet
            except cv2.error as exc:
                print(f"[face] FaceDetectorYN init failed ({exc})", file=sys.stderr)

    # 2. Pure cv2.dnn UltraFace RFB-320 ONNX (works on OpenCV 5 builds without objdetect)
    if hasattr(cv2, "dnn"):
        uf_path = model_dir / "version-RFB-320.onnx"
        if not uf_path.exists():
            try:
                uf_path.parent.mkdir(parents=True, exist_ok=True)
                print(f"[face] Downloading UltraFace RFB-320 ONNX (1.2 MB) -> {uf_path}")
                urllib.request.urlretrieve(ULTRAFACE_URL, str(uf_path))  # noqa: S310
            except OSError as exc:
                print(f"[face] UltraFace download failed ({exc})", file=sys.stderr)
        if uf_path.exists():
            try:
                net = cv2.dnn.readNetFromONNX(str(uf_path))
                out_names = list(net.getUnconnectedOutLayersNames())

                def _detect_ultraface(small_bgr: object) -> list[tuple[int, int, int, int]]:
                    inp = cv2.resize(small_bgr, (320, 240))
                    blob = cv2.dnn.blobFromImage(
                        inp, 1.0 / 128.0, (320, 240), (127.0, 127.0, 127.0), swapRB=True
                    )
                    net.setInput(blob)
                    outs = net.forward(out_names)
                    scores_arr = next(a for a in outs if a.shape[-1] == 2)
                    boxes_arr = next(a for a in outs if a.shape[-1] == 4)
                    probs = scores_arr[0, :, 1]
                    mask = probs > 0.65
                    if not np.any(mask):
                        return []
                    cand_boxes = boxes_arr[0, mask]
                    cand_probs = probs[mask]
                    best = int(np.argmax(cand_probs))
                    x1, y1, x2, y2 = cand_boxes[best]
                    bx = max(0, round(float(x1) * det_w))
                    by = max(0, round(float(y1) * det_h))
                    bw = max(1, round(float(x2 - x1) * det_w))
                    bh = max(1, round(float(y2 - y1) * det_h))
                    return [(bx, by, bw, bh)]

                print("[face] Using OpenCV DNN UltraFace RFB-320 ONNX detector")
                return _detect_ultraface
            except cv2.error as exc:
                print(f"[face] UltraFace DNN init failed ({exc})", file=sys.stderr)

    # 3. Legacy OpenCV 4 Haar Cascade fallback
    if hasattr(cv2, "CascadeClassifier") and hasattr(cv2, "data"):
        cascade_path = Path(cv2.data.haarcascades) / "haarcascade_frontalface_default.xml"
        cascade = cv2.CascadeClassifier(str(cascade_path))
        if not cascade.empty():

            def _detect_haar(small_bgr: object) -> list[tuple[int, int, int, int]]:
                gray = cv2.cvtColor(small_bgr, cv2.COLOR_BGR2GRAY)
                gray = cv2.equalizeHist(gray)
                rects = cascade.detectMultiScale(
                    gray, scaleFactor=1.15, minNeighbors=4, minSize=(28, 28)
                )
                return [(int(r[0]), int(r[1]), int(r[2]), int(r[3])) for r in rects]

            print("[face] Using OpenCV Haar cascade face detector")
            return _detect_haar

    print("[face] No OpenCV face detector available", file=sys.stderr)
    return None


def camera_worker(state: PreviewState, width: int, height: int, fps: int) -> None:
    import cv2  # type: ignore[import-not-found]

    cap = cv2.VideoCapture(state.device, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, fps)
    apply_v4l2_controls(state.device, state.focus)

    if not cap.isOpened():
        raise RuntimeError(f"Failed to open camera device: {state.device}")

    det_w = max(160, width // 2)
    det_h = max(120, height // 2)
    detect_faces = build_face_detector(det_w, det_h, REPO_ROOT / "data" / "raw" / "models")

    frame_times: list[float] = []
    controls_reapplied = False
    frame_idx = 0
    last_bbox: tuple[int, int, int, int] | None = None
    last_face_seen = 0.0
    smooth_u: float | None = None
    smooth_v: float | None = None
    last_track_cmd = 0.0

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
            frame_idx += 1
            frame_times.append(now)
            frame_times = [t for t in frame_times if now - t <= 1.0]
            cur_fps = float(len(frame_times))

            overlay = frame.copy()
            h, w = overlay.shape[:2]
            scale_x = w / 640.0
            scale_y = h / 480.0
            cx = C922_CX_640 * scale_x
            cy = C922_CY_640 * scale_y
            fx = C922_FX_640 * scale_x
            fy = C922_FY_640 * scale_y

            with state.lock:
                track_on = state.face_track
                flip_pan = state.flip_pan
                flip_tilt = state.flip_tilt

            if track_on and detect_faces is not None:
                if frame_idx % 2 == 0:
                    small = cv2.resize(frame, (det_w, det_h))
                    faces = detect_faces(small)
                    if len(faces) > 0:
                        bx, by, bw, bh = max(faces, key=lambda r: r[2] * r[3])
                        sx = w / det_w
                        sy = h / det_h
                        last_bbox = (
                            round(bx * sx),
                            round(by * sy),
                            round(bw * sx),
                            round(bh * sy),
                        )
                        last_face_seen = now
                        u_raw = last_bbox[0] + 0.5 * last_bbox[2]
                        v_raw = last_bbox[1] + 0.45 * last_bbox[3]
                        if smooth_u is None or smooth_v is None:
                            smooth_u, smooth_v = u_raw, v_raw
                        else:
                            smooth_u = 0.55 * u_raw + 0.45 * smooth_u
                            smooth_v = 0.55 * v_raw + 0.45 * smooth_v

                locked = (
                    last_bbox is not None
                    and (now - last_face_seen) < 0.45
                    and smooth_u is not None
                    and smooth_v is not None
                )
                with state.lock:
                    state.face_locked = locked

                if locked and smooth_u is not None and smooth_v is not None:
                    bx, by, bw, bh = last_bbox  # type: ignore[misc]
                    cv2.rectangle(overlay, (bx, by), (bx + bw, by + bh), (255, 220, 0), 2)
                    cv2.line(
                        overlay,
                        (round(cx), round(cy)),
                        (round(smooth_u), round(smooth_v)),
                        (0, 255, 255),
                        1,
                        cv2.LINE_AA,
                    )
                    if now - last_track_cmd >= 0.065:
                        last_track_cmd = now
                        err_pan_deg = math.degrees(math.atan2(smooth_u - cx, fx))
                        err_tilt_deg = math.degrees(math.atan2(smooth_v - cy, fy))
                        pan_sign = -DEFAULT_PAN_SIGN if flip_pan else DEFAULT_PAN_SIGN
                        tilt_sign = -DEFAULT_TILT_SIGN if flip_tilt else DEFAULT_TILT_SIGN
                        d_pan = 0.0 if abs(err_pan_deg) < 1.2 else max(-2.8, min(2.8, 0.28 * err_pan_deg))
                        d_tilt = 0.0 if abs(err_tilt_deg) < 1.2 else max(-2.8, min(2.8, 0.28 * err_tilt_deg))
                        if d_pan != 0.0 or d_tilt != 0.0:
                            with state.lock:
                                cur_p, cur_t = state.pan_deg, state.tilt_deg
                            state.send_servo(cur_p + pan_sign * d_pan, cur_t + tilt_sign * d_tilt)
                else:
                    smooth_u = None
                    smooth_v = None
            else:
                last_bbox = None
                smooth_u = None
                smooth_v = None
                with state.lock:
                    state.face_locked = False

            cv2.drawMarker(
                overlay,
                (round(cx), round(cy)),
                (0, 255, 0),
                markerType=cv2.MARKER_CROSS,
                markerSize=24,
                thickness=1,
            )
            with state.lock:
                front_m = state.lidar_front_m
                focus_val = state.focus
            z_txt = f"{front_m:.2f}m" if front_m is not None else "n/a"
            cv2.putText(
                overlay,
                f"{w}x{h} {cur_fps:.1f}fps | focus={focus_val} | Z_front={z_txt}",
                (10, 24),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (0, 255, 0),
                1,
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
            if now - window_start >= 0.5:
                front = sector_median_distance_m(reader.recent_samples(), center_deg=0.0)
                with state.lock:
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
                    payload = {
                        "fps": state.fps,
                        "focus": state.focus,
                        "captures": state.capture_count,
                        "lidar_front_m": state.lidar_front_m,
                        "lidar_pts_s": state.lidar_pts_s,
                        "mcu_connected": state.mcu_ser is not None,
                        "pan_deg": state.pan_deg,
                        "tilt_deg": state.tilt_deg,
                        "face_track": state.face_track,
                        "face_locked": state.face_locked,
                    }
                body = json.dumps(payload).encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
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
                body = json.dumps({"count": idx, "file": fname}).encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            if parsed.path == "/focus":
                qs = parse_qs(parsed.query)
                val = int(qs.get("val", [str(state.focus)])[0])
                val = max(0, min(250, val))
                apply_v4l2_controls(state.device, val)
                with state.lock:
                    state.focus = val
                body = json.dumps({"focus": val}).encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            if parsed.path == "/servo":
                qs = parse_qs(parsed.query)
                pan_req = float(qs.get("pan", [str(state.pan_deg)])[0])
                tilt_req = float(qs.get("tilt", [str(state.tilt_deg)])[0])
                ok, pan, tilt = state.send_servo(pan_req, tilt_req)
                body = json.dumps({"connected": ok, "pan": pan, "tilt": tilt}).encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            if parsed.path == "/home":
                with state.lock:
                    state.face_track = False
                    state.face_locked = False
                ok = state.home_servos()
                body = json.dumps({"connected": ok, "pan": 90.0, "tilt": 90.0}).encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            if parsed.path == "/track":
                qs = parse_qs(parsed.query)
                en = qs.get("enable", ["0"])[0] == "1"
                fp = qs.get("flip_pan", ["0"])[0] == "1"
                ft = qs.get("flip_tilt", ["0"])[0] == "1"
                with state.lock:
                    state.face_track = en
                    state.flip_pan = fp
                    state.flip_tilt = ft
                    if not en:
                        state.face_locked = False
                    locked = state.face_locked
                body = json.dumps({"face_track": en, "face_locked": locked}).encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            self.send_error(HTTPStatus.NOT_FOUND)

    return Handler


def main() -> None:
    parser = argparse.ArgumentParser(description="Sentinel Turret MJPEG + RPLIDAR live preview")
    parser.add_argument("--device", default="/dev/video0", help="V4L2 camera device")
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

    state = PreviewState(device=args.device, focus=args.focus, save_dir=args.save_dir)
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
    print(f"Live preview ready -> http://turret.local:{args.port}/  (Ctrl+C to stop)")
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
