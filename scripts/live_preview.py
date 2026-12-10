"""Headless MJPEG camera preview, focus calibration, and RPLIDAR A1 HUD server.

Run on Raspberry Pi 5 and open http://turret.local:8000 from your Tower or Mac.
"""

from __future__ import annotations

import argparse
import contextlib
import json
import shutil
import subprocess
import sys
import threading
import time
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
  </div>
  <script>
    let lastServoSend = 0;
    function onServoSlide() {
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

    frame_times: list[float] = []
    controls_reapplied = False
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
            frame_times.append(now)
            frame_times = [t for t in frame_times if now - t <= 1.0]
            cur_fps = float(len(frame_times))

            overlay = frame.copy()
            h, w = overlay.shape[:2]
            cv2.drawMarker(
                overlay,
                (w // 2, h // 2),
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
                ok = state.home_servos()
                body = json.dumps({"connected": ok, "pan": 90.0, "tilt": 90.0}).encode("utf-8")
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
    parser.add_argument("--mcu-port", default="/dev/ttyACM0", help="ESP32-S3 / Uno serial device")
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
    if not args.no_mcu and Path(args.mcu_port).exists():
        state.connect_mcu(args.mcu_port)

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
