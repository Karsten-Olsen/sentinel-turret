"""Unit tests for sentinel_ai.tracker_pipeline (EXP-002/003/004/005 live stack)."""

from __future__ import annotations

import math
import struct
from pathlib import Path

import numpy as np
import pytest

from sentinel_ai.rplidar_a1 import LidarSample
from sentinel_ai.tracker_pipeline import (
    MODE_PID,
    MSG_TLM,
    STATUS_WATCHDOG_TRIPPED,
    SYNC_0,
    SYNC_1,
    TLM_PAYLOAD_LEN,
    CameraIntrinsics,
    KalmanFilter2D,
    classify_lidar_radar_points,
    crc8,
    decode_tlm_stream,
    decode_yunet_ort,
    encode_cmd_binary,
    ransac_sector_depth_m,
)


def test_camera_intrinsics_center_and_signs() -> None:
    cam = CameraIntrinsics.from_json(Path("config/camera_c922.json"))
    pan0, tilt0 = cam.pixel_to_bearing_rad(cam.cx, cam.cy, 640, 480)
    assert abs(pan0) < 1e-6
    assert abs(tilt0) < 1e-6

    # Right & below center -> positive pan and tilt errors
    pan_r, tilt_d = cam.pixel_to_bearing_rad(cam.cx + 120.0, cam.cy + 80.0, 640, 480)
    assert pan_r > 0.1
    assert tilt_d > 0.08

    # Round-trip projection back to pixel
    u_back, v_back = cam.bearing_rad_to_pixel(pan_r, tilt_d, 640, 480)
    assert abs(u_back - (cam.cx + 120.0)) < 5.0
    assert abs(v_back - (cam.cy + 80.0)) < 5.0


def test_kalman_world_frame_velocity_and_coasting() -> None:
    kf = KalmanFilter2D(process_noise_q=4000.0, meas_noise_r=1.0)
    dt = 1.0 / 30.0
    v_true = 24.0  # deg/s
    for step in range(25):
        t = step * dt
        kf.predict(dt)
        kf.update(90.0 + v_true * t, 85.0)

    vx, vy = kf.velocity_deg_s
    assert abs(vx - v_true) < 2.5
    assert abs(vy) < 1.5

    # Coast 5 frames with no measurement (occlusion)
    pan_before = kf.x[0]
    for _ in range(5):
        pan_pred, _ = kf.predict(dt)
    assert pan_pred > pan_before + 3.0


def test_ransac_rejects_background_wall_outliers() -> None:
    # 6 foreground person hits around 1.80m + 3 background wall hits around 3.80m
    samples = [
        LidarSample(False, 45, 0.0 + i * 0.5, 1.80 + (i - 2.5) * 0.008) for i in range(6)
    ] + [
        LidarSample(False, 45, 358.5 + i * 0.5, 3.80 + i * 0.01) for i in range(3)
    ]
    res = ransac_sector_depth_m(samples, center_deg=0.0, half_width_deg=6.0)
    assert res is not None
    assert res.total == 9
    assert res.inliers == 6
    assert abs(res.depth_m - 1.80) < 0.03

    classified = classify_lidar_radar_points(samples, center_deg=0.0, ransac=res, half_width_deg=6.0)
    inliers = [p for p in classified if p[2] == 1]
    outliers = [p for p in classified if p[2] == 2]
    assert len(inliers) == 6
    assert len(outliers) == 3


def test_binary_cmd_and_tlm_crc_roundtrip() -> None:
    pkt = encode_cmd_binary(seq=42, pan_err_rad=0.12, tilt_err_rad=-0.05, mode=MODE_PID)
    assert len(pkt) == 18
    assert pkt[0] == SYNC_0 and pkt[1] == SYNC_1
    assert pkt[-1] == crc8(pkt[2:-1])

    # Build a valid telemetry frame preceded by junk bytes
    payload = struct.pack("<IffffB", 123456, 84.5, 92.0, 0.01, -0.02, STATUS_WATCHDOG_TRIPPED)
    hdr = bytes([SYNC_0, SYNC_1, MSG_TLM, TLM_PAYLOAD_LEN])
    valid_tlm = hdr + payload + bytes([crc8(hdr[2:] + payload)])
    corrupt_tlm = valid_tlm[:-1] + bytes([valid_tlm[-1] ^ 0xFF])

    buf = bytearray(b"NOISE" + corrupt_tlm + valid_tlm)
    frames = decode_tlm_stream(buf)
    assert len(frames) == 1
    assert frames[0].mcu_timestamp_us == 123456
    assert math.isclose(frames[0].pan_deg, 84.5, abs_tol=1e-4)
    assert math.isclose(frames[0].tilt_deg, 92.0, abs_tol=1e-4)
    assert frames[0].watchdog_tripped is True


@pytest.mark.parametrize("stride_idx,stride", [(0, 8), (1, 16), (2, 32)])
def test_decode_yunet_ort_single_face(stride_idx: int, stride: int) -> None:
    sizes = [80 * 80, 40 * 40, 20 * 20]
    cls_list = [np.zeros((1, n, 1), dtype=np.float32) for n in sizes]
    obj_list = [np.zeros((1, n, 1), dtype=np.float32) for n in sizes]
    bbox_list = [np.zeros((1, n, 4), dtype=np.float32) for n in sizes]
    kps_list = [np.zeros((1, n, 10), dtype=np.float32) for n in sizes]

    cols = 640 // stride
    r, c = 5, 7
    cell = r * cols + c
    cls_list[stride_idx][0, cell, 0] = 0.81
    obj_list[stride_idx][0, cell, 0] = 1.0
    # cx = (7 + 0.5)*stride, cy = (5 + 0.25)*stride, w = e^1 * stride, h = e^1 * stride
    bbox_list[stride_idx][0, cell, :] = [0.5, 0.25, 1.0, 1.0]

    outputs = cls_list + obj_list + bbox_list + kps_list
    dets = decode_yunet_ort(outputs, input_w=640, input_h=640, score_thresh=0.5)
    assert len(dets) == 1
    x1, y1, bw, bh, score = dets[0]
    expected_w = math.exp(1.0) * stride
    assert math.isclose(score, 0.9, abs_tol=1e-3)
    assert math.isclose(bw, expected_w, rel_tol=1e-3)
    assert math.isclose(bh, expected_w, rel_tol=1e-3)
    assert math.isclose(x1 + 0.5 * bw, (c + 0.5) * stride, abs_tol=1e-3)
    assert math.isclose(y1 + 0.5 * bh, (r + 0.25) * stride, abs_tol=1e-3)
