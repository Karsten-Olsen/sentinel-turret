"""Lightweight Slamtec RPLIDAR A1 standard-scan protocol parser and reader."""

from __future__ import annotations

import contextlib
import statistics
import time
from collections import deque
from dataclasses import dataclass

RPLIDAR_SYNC_BYTE = 0xA5
RPLIDAR_SYNC_BYTE2 = 0x5A
CMD_STOP = bytes([RPLIDAR_SYNC_BYTE, 0x25])
CMD_SCAN = bytes([RPLIDAR_SYNC_BYTE, 0x20])
DESCRIPTOR_LEN = 7
NODE_LEN = 5


@dataclass(frozen=True)
class LidarSample:
    new_scan: bool
    quality: int
    angle_deg: float
    distance_m: float


def parse_scan_node(raw: bytes) -> LidarSample | None:
    """Parse a 5-byte RPLIDAR A1 standard scan measurement node.

    Returns None when framing check bits fail.
    """
    if len(raw) != NODE_LEN:
        return None
    b0, b1, b2, b3, b4 = raw
    start_flag = b0 & 0x01
    inv_start_flag = (b0 >> 1) & 0x01
    check_bit = b1 & 0x01
    if start_flag == inv_start_flag or check_bit != 1:
        return None

    quality = b0 >> 2
    angle_q6 = (b1 >> 1) | (b2 << 7)
    dist_q2 = b3 | (b4 << 8)
    return LidarSample(
        new_scan=bool(start_flag),
        quality=quality,
        angle_deg=angle_q6 / 64.0,
        distance_m=(dist_q2 / 4.0) / 1000.0,
    )


def parse_scan_stream(buf: bytearray) -> list[LidarSample]:
    """Parse all complete 5-byte scan nodes from a mutable RX buffer.

    Consumed bytes are removed from ``buf``; an incomplete trailing node is kept.
    On a framing error, one byte is dropped to resynchronize (same policy as read_sample).
    """
    samples: list[LidarSample] = []
    idx = 0
    n = len(buf)
    while idx + NODE_LEN <= n:
        sample = parse_scan_node(bytes(buf[idx : idx + NODE_LEN]))
        if sample is None:
            idx += 1
            continue
        samples.append(sample)
        idx += NODE_LEN
    del buf[:idx]
    return samples


def angular_distance_deg(a: float, b: float) -> float:
    """Smallest signed-magnitude circular difference in degrees in [0, 180]."""
    diff = abs((a - b) % 360.0)
    return min(diff, 360.0 - diff)


def sector_median_distance_m(
    samples: list[LidarSample],
    center_deg: float = 0.0,
    half_width_deg: float = 10.0,
    min_quality: int = 10,
    min_range_m: float = 0.15,
    max_range_m: float = 12.0,
) -> float | None:
    """Return median valid distance (m) inside [center_deg +/- half_width_deg]."""
    valid = [
        s.distance_m
        for s in samples
        if s.quality >= min_quality
        and min_range_m <= s.distance_m <= max_range_m
        and angular_distance_deg(s.angle_deg, center_deg) <= half_width_deg
    ]
    if not valid:
        return None
    return float(statistics.median(valid))


class RplidarReader:
    """Blocking iterator/helper over a serial RPLIDAR A1 stream (requires pyserial)."""

    def __init__(self, port: str, baudrate: int = 115200, timeout_s: float = 1.0) -> None:
        self.port = port
        self.baudrate = baudrate
        self.timeout_s = timeout_s
        self._ser = None
        self._recent: deque[LidarSample] = deque(maxlen=400)
        self._rx_buf = bytearray()

    def open(self) -> None:
        import serial  # type: ignore[import-untyped]

        ser = serial.Serial(self.port, baudrate=self.baudrate, timeout=self.timeout_s)
        # DTR=False enables the RPLIDAR A1 motor on the CP2102 USB adapter.
        ser.dtr = False
        ser.write(CMD_STOP)
        time.sleep(0.05)
        ser.reset_input_buffer()
        ser.write(CMD_SCAN)
        descriptor = ser.read(DESCRIPTOR_LEN)
        if (
            len(descriptor) != DESCRIPTOR_LEN
            or descriptor[0] != RPLIDAR_SYNC_BYTE
            or descriptor[1] != RPLIDAR_SYNC_BYTE2
        ):
            ser.close()
            raise RuntimeError(f"Unexpected RPLIDAR descriptor: {descriptor!r}")
        self._ser = ser

    def read_sample(self) -> LidarSample | None:
        if self._ser is None:
            raise RuntimeError("RplidarReader is not open")
        raw = self._ser.read(NODE_LEN)
        if len(raw) != NODE_LEN:
            return None
        sample = parse_scan_node(raw)
        if sample is None:
            # Drop 1 byte to resynchronize on framing error.
            self._ser.read(1)
            return None
        self._recent.append(sample)
        return sample

    def read_samples(self) -> list[LidarSample]:
        """Bulk-read all waiting bytes and parse every complete node (one syscall per batch).

        Blocks for up to one node if nothing is waiting, so callers never busy-spin.
        """
        if self._ser is None:
            raise RuntimeError("RplidarReader is not open")
        waiting = getattr(self._ser, "in_waiting", 0)
        chunk = self._ser.read(waiting if waiting > 0 else NODE_LEN)
        if not chunk:
            return []
        self._rx_buf.extend(chunk)
        samples = parse_scan_stream(self._rx_buf)
        self._recent.extend(samples)
        return samples

    def recent_samples(self) -> list[LidarSample]:
        return list(self._recent)

    def close(self) -> None:
        if self._ser is not None:
            with contextlib.suppress(OSError):
                self._ser.write(CMD_STOP)
                time.sleep(0.02)
            try:
                self._ser.close()
            finally:
                self._ser = None
