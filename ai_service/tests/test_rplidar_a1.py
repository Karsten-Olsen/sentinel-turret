"""Unit tests for Slamtec RPLIDAR A1 standard scan parser."""

from __future__ import annotations

import pytest

from sentinel_ai.rplidar_a1 import (
    LidarSample,
    angular_distance_deg,
    parse_scan_node,
    parse_scan_stream,
    sector_median_distance_m,
)


def _encode_node(new_scan: bool, quality: int, angle_deg: float, distance_m: float) -> bytes:
    s = 1 if new_scan else 0
    inv_s = 1 - s
    b0 = ((quality & 0x3F) << 2) | (inv_s << 1) | s
    angle_q6 = round(angle_deg * 64.0)
    b1 = ((angle_q6 & 0x7F) << 1) | 0x01
    b2 = (angle_q6 >> 7) & 0xFF
    dist_q2 = round(distance_m * 1000.0 * 4.0)
    b3 = dist_q2 & 0xFF
    b4 = (dist_q2 >> 8) & 0xFF
    return bytes([b0, b1, b2, b3, b4])


def test_parse_scan_node_valid_roundtrip() -> None:
    raw = _encode_node(new_scan=True, quality=47, angle_deg=123.5, distance_m=1.75)
    sample = parse_scan_node(raw)
    assert sample is not None
    assert sample.new_scan is True
    assert sample.quality == 47
    assert sample.angle_deg == pytest.approx(123.5, abs=0.02)
    assert sample.distance_m == pytest.approx(1.75, abs=0.001)


@pytest.mark.parametrize(
    "bad_raw",
    [
        b"\x00\x01\x00\x00\x00",  # S == !S (both 0)
        b"\x03\x01\x00\x00\x00",  # S == !S (both 1)
        b"\x01\x00\x00\x00\x00",  # check bit C == 0
        b"\x01\x01\x00",  # wrong length
    ],
)
def test_parse_scan_node_rejects_invalid_framing(bad_raw: bytes) -> None:
    assert parse_scan_node(bad_raw) is None


def test_parse_scan_stream_resyncs_and_keeps_partial_tail() -> None:
    # Arrange: junk byte + 2 valid nodes + 3-byte partial node
    n1 = _encode_node(True, 40, 10.0, 1.00)
    n2 = _encode_node(False, 41, 11.0, 1.10)
    partial = _encode_node(False, 42, 12.0, 1.20)[:3]
    buf = bytearray(b"\x00" + n1 + n2 + partial)

    # Act
    samples = parse_scan_stream(buf)

    # Assert
    assert len(samples) == 2
    assert samples[0].distance_m == pytest.approx(1.00, abs=0.001)
    assert samples[1].angle_deg == pytest.approx(11.0, abs=0.02)
    assert bytes(buf) == partial


def test_angular_distance_wraps_around_zero() -> None:
    assert angular_distance_deg(355.0, 5.0) == pytest.approx(10.0)
    assert angular_distance_deg(10.0, 350.0) == pytest.approx(20.0)


def test_sector_median_filters_outliers_and_low_quality() -> None:
    samples = [
        LidarSample(False, 40, 358.0, 1.20),
        LidarSample(False, 45, 2.0, 1.24),
        LidarSample(False, 45, 5.0, 1.22),
        LidarSample(False, 2, 0.0, 0.30),  # low quality ignored
        LidarSample(False, 45, 90.0, 5.00),  # outside sector ignored
        LidarSample(False, 45, 1.0, 0.0),  # zero range ignored
    ]
    med = sector_median_distance_m(samples, center_deg=0.0, half_width_deg=10.0)
    assert med == pytest.approx(1.22)
