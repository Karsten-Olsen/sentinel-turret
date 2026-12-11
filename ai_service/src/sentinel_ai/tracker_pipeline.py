"""Full-stack live perception, filtering, LiDAR fusion, and binary MCU framing.

Bridges the verified EXP-001 through EXP-005 algorithms into the live Pi 5 runner:
- Calibrated Brown-Conrady pinhole bearing projection (EXP-004)
- Constant-velocity 2D Kalman filter with Joseph-form covariance update (EXP-002)
- 1D RANSAC LiDAR sector depth estimation rejecting background clutter (EXP-004)
- Packed Binary CRC-8 serial framing matching firmware/include/serial_protocol.h (EXP-005)
- Anchor-free YuNet ONNX Runtime output decoder with NMS (EXP-003)
"""

from __future__ import annotations

import json
import math
import struct
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from sentinel_ai.rplidar_a1 import LidarSample, angular_distance_deg

# Binary protocol constants (mirroring firmware/include/serial_protocol.h)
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
STATUS_PAN_CLAMPED = 1 << 1
STATUS_TILT_CLAMPED = 1 << 2


def crc8(data: bytes) -> int:
    """CRC-8/SMBUS (poly 0x07, init 0x00) matching firmware/include/serial_protocol.h."""
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
    return crc


def encode_cmd_binary(seq: int, pan_err_rad: float, tilt_err_rad: float, mode: int) -> bytes:
    """Encode an 18-byte Packed Binary CRC-8 CommandPacket for the ESP32-S3."""
    payload = struct.pack("<IffB", seq & 0xFFFFFFFF, pan_err_rad, tilt_err_rad, mode & 0xFF)
    header = bytes([SYNC_0, SYNC_1, MSG_CMD, len(payload)])
    return header + payload + bytes([crc8(header[2:] + payload)])


@dataclass(frozen=True)
class TelemetryFrame:
    mcu_timestamp_us: int
    pan_deg: float
    tilt_deg: float
    pan_err_rad: float
    tilt_err_rad: float
    status_flags: int

    @property
    def watchdog_tripped(self) -> bool:
        return bool(self.status_flags & STATUS_WATCHDOG_TRIPPED)


def decode_tlm_stream(buf: bytearray) -> list[TelemetryFrame]:
    """Extract all valid 26-byte CRC-8 TelemetryPackets from a mutable RX buffer."""
    frames: list[TelemetryFrame] = []
    idx = 0
    n = len(buf)
    while idx + TLM_FRAME_LEN <= n:
        if (
            buf[idx] == SYNC_0
            and buf[idx + 1] == SYNC_1
            and buf[idx + 2] == MSG_TLM
            and buf[idx + 3] == TLM_PAYLOAD_LEN
            and buf[idx + 25] == crc8(bytes(buf[idx + 2 : idx + 25]))
        ):
            ts_us, pan_d, tilt_d, pan_e, tilt_e, flags = struct.unpack(
                "<IffffB", buf[idx + 4 : idx + 25]
            )
            frames.append(TelemetryFrame(ts_us, pan_d, tilt_d, pan_e, tilt_e, flags))
            idx += TLM_FRAME_LEN
            continue
        idx += 1
    del buf[:idx]
    return frames


@dataclass(frozen=True)
class CameraIntrinsics:
    """Calibrated pinhole + Brown-Conrady distortion model (mirrors vision_cpp CameraModel)."""

    fx: float = 702.5824
    fy: float = 702.1490
    cx: float = 310.6547
    cy: float = 236.8805
    k1: float = 0.065156
    k2: float = 0.196697
    p1: float = -0.004220
    p2: float = -0.004567
    k3: float = -0.747656
    calib_width: int = 640
    calib_height: int = 480

    @classmethod
    def from_json(cls, path: Path) -> CameraIntrinsics:
        if not path.exists():
            return cls()
        data = json.loads(path.read_text(encoding="utf-8"))
        intr = data.get("intrinsics", {})
        dist = data.get("distortion_brown_conrady", {})
        return cls(
            fx=float(intr.get("fx", cls.fx)),
            fy=float(intr.get("fy", cls.fy)),
            cx=float(intr.get("cx", cls.cx)),
            cy=float(intr.get("cy", cls.cy)),
            k1=float(dist.get("k1", cls.k1)),
            k2=float(dist.get("k2", cls.k2)),
            p1=float(dist.get("p1", cls.p1)),
            p2=float(dist.get("p2", cls.p2)),
            k3=float(dist.get("k3", cls.k3)),
            calib_width=int(data.get("image_width", cls.calib_width)),
            calib_height=int(data.get("image_height", cls.calib_height)),
        )

    def scaled(self, frame_w: int, frame_h: int) -> tuple[float, float, float, float]:
        sx = frame_w / float(self.calib_width)
        sy = frame_h / float(self.calib_height)
        return self.fx * sx, self.fy * sy, self.cx * sx, self.cy * sy

    def pixel_to_bearing_rad(
        self, u: float, v: float, frame_w: int = 640, frame_h: int = 480, iters: int = 5
    ) -> tuple[float, float]:
        """Undistort pixel (u, v) and return (pan_err_rad, tilt_err_rad)."""
        fx, fy, cx, cy = self.scaled(frame_w, frame_h)
        xd = (u - cx) / fx
        yd = (v - cy) / fy
        x, y = xd, yd
        for _ in range(iters):
            r2 = x * x + y * y
            radial = 1.0 + self.k1 * r2 + self.k2 * r2 * r2 + self.k3 * r2 * r2 * r2
            dx = 2.0 * self.p1 * x * y + self.p2 * (r2 + 2.0 * x * x)
            dy = self.p1 * (r2 + 2.0 * y * y) + 2.0 * self.p2 * x * y
            x = (xd - dx) / radial
            y = (yd - dy) / radial
        return math.atan(x), math.atan(y)

    def bearing_rad_to_pixel(
        self, pan_err_rad: float, tilt_err_rad: float, frame_w: int = 640, frame_h: int = 480
    ) -> tuple[float, float]:
        """Project undistorted bearing (rad) back to approximate image pixel for HUD overlay."""
        fx, fy, cx, cy = self.scaled(frame_w, frame_h)
        return cx + fx * math.tan(pan_err_rad), cy + fy * math.tan(tilt_err_rad)


class KalmanFilter2D:
    """4-state constant-velocity Kalman filter [pan, tilt, v_pan, v_tilt] in degrees.

    Uses the exact Joseph-form covariance update and EXP-002 tuned noise parameters
    (q = 4000 deg^2/s^4, r = 1.0 deg^2) operating in world-frame turret angles so
    turret motion never fights target velocity estimation.
    """

    def __init__(self, process_noise_q: float = 4000.0, meas_noise_r: float = 1.0) -> None:
        self.q = float(process_noise_q)
        self.r = float(meas_noise_r)
        self.x = np.zeros(4, dtype=np.float64)
        self.P = np.eye(4, dtype=np.float64) * 100.0
        self._H = np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]], dtype=np.float64)
        self._R = np.eye(2, dtype=np.float64) * self.r
        self._I = np.eye(4, dtype=np.float64)
        self.initialized = False

    def reset(self) -> None:
        self.x[:] = 0.0
        self.P = np.eye(4, dtype=np.float64) * 100.0
        self.initialized = False

    def set_process_noise(self, process_noise_q: float) -> None:
        self.q = max(1.0, min(200000.0, float(process_noise_q)))

    def init(self, pan_deg: float, tilt_deg: float) -> None:
        self.x = np.array([pan_deg, tilt_deg, 0.0, 0.0], dtype=np.float64)
        self.P = np.diag([4.0, 4.0, 400.0, 400.0])
        self.initialized = True

    def predict(self, dt: float) -> tuple[float, float]:
        if not self.initialized:
            return 90.0, 90.0
        dt = max(1e-4, min(0.25, float(dt)))
        F = np.array(
            [
                [1.0, 0.0, dt, 0.0],
                [0.0, 1.0, 0.0, dt],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        dt2 = dt * dt
        dt3 = 0.5 * dt2 * dt
        dt4 = 0.25 * dt2 * dt2
        Q = self.q * np.array(
            [
                [dt4, 0.0, dt3, 0.0],
                [0.0, dt4, 0.0, dt3],
                [dt3, 0.0, dt2, 0.0],
                [0.0, dt3, 0.0, dt2],
            ],
            dtype=np.float64,
        )
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        return float(self.x[0]), float(self.x[1])

    def update(self, meas_pan_deg: float, meas_tilt_deg: float) -> tuple[float, float]:
        if not self.initialized:
            self.init(meas_pan_deg, meas_tilt_deg)
            return float(self.x[0]), float(self.x[1])
        z = np.array([meas_pan_deg, meas_tilt_deg], dtype=np.float64)
        y = z - self._H @ self.x
        S = self._H @ self.P @ self._H.T + self._R
        K = self.P @ self._H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        IKH = self._I - K @ self._H
        self.P = IKH @ self.P @ IKH.T + K @ self._R @ K.T
        return float(self.x[0]), float(self.x[1])

    @property
    def velocity_deg_s(self) -> tuple[float, float]:
        return float(self.x[2]), float(self.x[3])


@dataclass(frozen=True)
class RansacDepthResult:
    depth_m: float
    inliers: int
    total: int


def classify_lidar_radar_points(
    samples: list[LidarSample],
    center_deg: float,
    ransac: RansacDepthResult | None,
    half_width_deg: float = 8.0,
    inlier_thresh_m: float = 0.12,
    min_quality: int = 10,
    min_range_m: float = 0.20,
    max_range_m: float = 4.5,
) -> list[tuple[float, float, int]]:
    """Classify 360-deg LiDAR points for live radar visualization.

    Returns [(angle_deg, distance_m, cls), ...] where:
      cls = 0: ambient point outside the turret look-cone
      cls = 1: RANSAC inlier (foreground target consensus)
      cls = 2: RANSAC outlier inside look-cone (rejected background wall/clutter)
    """
    pts: list[tuple[float, float, int]] = []
    for s in samples:
        if s.quality < min_quality or not (min_range_m <= s.distance_m <= max_range_m):
            continue
        in_cone = angular_distance_deg(s.angle_deg, center_deg) <= half_width_deg
        if not in_cone or ransac is None:
            cls = 0
        elif abs(s.distance_m - ransac.depth_m) <= inlier_thresh_m:
            cls = 1
        else:
            cls = 2
        pts.append((round(s.angle_deg, 1), round(s.distance_m, 3), cls))
    return pts


def ransac_sector_depth_m(
    samples: list[LidarSample],
    center_deg: float = 0.0,
    half_width_deg: float = 8.0,
    inlier_thresh_m: float = 0.12,
    min_quality: int = 10,
    min_range_m: float = 0.20,
    max_range_m: float = 6.0,
) -> RansacDepthResult | None:
    """1D RANSAC consensus depth estimator over a LiDAR angular sector (EXP-004).

    When a target stands in front of a background wall, naive averaging biases depth
    between target and wall. 1D consensus finds the dominant cluster; on ties it
    prefers the closer (foreground) cluster matching C++ LidarCameraFusion.
    """
    candidates = [
        s.distance_m
        for s in samples
        if s.quality >= min_quality
        and min_range_m <= s.distance_m <= max_range_m
        and angular_distance_deg(s.angle_deg, center_deg) <= half_width_deg
    ]
    n = len(candidates)
    if n == 0:
        return None
    if n == 1:
        return RansacDepthResult(depth_m=float(candidates[0]), inliers=1, total=1)

    best_inliers: list[float] = []
    best_depth = float("inf")
    for hyp in candidates:
        inliers = [d for d in candidates if abs(d - hyp) <= inlier_thresh_m]
        mean_d = sum(inliers) / len(inliers)
        if len(inliers) > len(best_inliers) or (
            len(inliers) == len(best_inliers) and mean_d < best_depth
        ):
            best_inliers = inliers
            best_depth = mean_d

    return RansacDepthResult(depth_m=best_depth, inliers=len(best_inliers), total=n)


def decode_yunet_ort(
    outputs: list[np.ndarray],
    input_w: int = 640,
    input_h: int = 640,
    score_thresh: float = 0.55,
    nms_iou_thresh: float = 0.30,
) -> list[tuple[float, float, float, float, float]]:
    """Decode YuNet 12-tensor ONNX Runtime output into [(x1, y1, w, h, score), ...].

    YuNet outputs 12 tensors ordered as:
      cls_8, cls_16, cls_32, obj_8, obj_16, obj_32, bbox_8, bbox_16, bbox_32, kps_*
    """
    if len(outputs) < 9:
        return []

    strides = (8, 16, 32)
    boxes_list: list[np.ndarray] = []
    scores_list: list[np.ndarray] = []

    for s_idx, stride in enumerate(strides):
        cls_arr = np.clip(outputs[s_idx].reshape(-1), 0.0, 1.0)
        obj_arr = np.clip(outputs[3 + s_idx].reshape(-1), 0.0, 1.0)
        bbox_arr = outputs[6 + s_idx].reshape(-1, 4)

        scores = np.sqrt(cls_arr * obj_arr)
        keep = np.nonzero(scores >= score_thresh)[0]
        if keep.size == 0:
            continue

        cols = input_w // stride
        rows = keep // cols
        col_idx = keep % cols

        b = bbox_arr[keep]
        cx = (col_idx + b[:, 0]) * stride
        cy = (rows + b[:, 1]) * stride
        bw = np.exp(np.clip(b[:, 2], -10.0, 10.0)) * stride
        bh = np.exp(np.clip(b[:, 3], -10.0, 10.0)) * stride
        x1 = cx - 0.5 * bw
        y1 = cy - 0.5 * bh

        boxes_list.append(np.stack([x1, y1, bw, bh], axis=1))
        scores_list.append(scores[keep])

    if not boxes_list:
        return []

    all_boxes = np.concatenate(boxes_list, axis=0)
    all_scores = np.concatenate(scores_list, axis=0)
    order = np.argsort(-all_scores)

    kept: list[tuple[float, float, float, float, float]] = []
    while order.size > 0:
        i = int(order[0])
        bx, by, bw, bh = all_boxes[i]
        kept.append((float(bx), float(by), float(bw), float(bh), float(all_scores[i])))
        if order.size == 1:
            break
        rest = order[1:]
        rx1 = np.maximum(bx, all_boxes[rest, 0])
        ry1 = np.maximum(by, all_boxes[rest, 1])
        rx2 = np.minimum(bx + bw, all_boxes[rest, 0] + all_boxes[rest, 2])
        ry2 = np.minimum(by + bh, all_boxes[rest, 1] + all_boxes[rest, 3])
        inter = np.maximum(0.0, rx2 - rx1) * np.maximum(0.0, ry2 - ry1)
        area_i = max(1e-6, bw * bh)
        area_r = np.maximum(1e-6, all_boxes[rest, 2] * all_boxes[rest, 3])
        iou = inter / (area_i + area_r - inter + 1e-6)
        order = rest[iou <= nms_iou_thresh]

    return kept
