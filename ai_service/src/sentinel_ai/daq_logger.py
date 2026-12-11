"""Producer-Consumer DAQ logger with bounded queue (FYS4240 L4-L5, EXP-005).

Decouples high-rate real-time telemetry ingestion from blocking disk writes so file I/O
never stalls the perception or control loop. Supports both ASCII CSV and fixed-size
packed binary records for framing overhead comparisons.
"""

from __future__ import annotations

import csv
import queue
import struct
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Literal

LogFormat = Literal["csv", "binary"]

# Little-endian binary record:
#   host_monotonic_ns (u64), mcu_timestamp_us (u32),
#   pan_deg, tilt_deg, pan_err_rad, tilt_err_rad (4x f32), status_flags (u8)
BINARY_RECORD_STRUCT = struct.Struct("<QIffffB")
CSV_COLUMNS = (
    "host_monotonic_ns",
    "mcu_timestamp_us",
    "pan_deg",
    "tilt_deg",
    "pan_err_rad",
    "tilt_err_rad",
    "status_flags",
)


@dataclass(frozen=True)
class DaqSample:
    mcu_timestamp_us: int
    pan_deg: float
    tilt_deg: float
    pan_err_rad: float
    tilt_err_rad: float
    status_flags: int = 0
    host_monotonic_ns: int = 0

    def with_host_timestamp(self) -> DaqSample:
        if self.host_monotonic_ns > 0:
            return self
        return DaqSample(
            mcu_timestamp_us=self.mcu_timestamp_us,
            pan_deg=self.pan_deg,
            tilt_deg=self.tilt_deg,
            pan_err_rad=self.pan_err_rad,
            tilt_err_rad=self.tilt_err_rad,
            status_flags=self.status_flags,
            host_monotonic_ns=time.monotonic_ns(),
        )


@dataclass(frozen=True)
class DaqStats:
    enqueued: int
    written: int
    dropped: int


class DaqLogger:
    """Non-blocking producer-consumer telemetry writer."""

    def __init__(
        self,
        output_path: str | Path,
        fmt: LogFormat = "csv",
        queue_capacity: int = 1024,
    ) -> None:
        if fmt not in ("csv", "binary"):
            raise ValueError(f"Unsupported DAQ format: {fmt}")
        if queue_capacity <= 0:
            raise ValueError("queue_capacity must be positive")

        self._path = Path(output_path)
        self._fmt: LogFormat = fmt
        self._queue: queue.Queue[DaqSample | None] = queue.Queue(maxsize=queue_capacity)
        self._lock = threading.Lock()
        self._enqueued = 0
        self._written = 0
        self._dropped = 0
        self._thread: threading.Thread | None = None
        self._started = False

    def start(self) -> None:
        if self._started:
            return
        self._path.parent.mkdir(parents=True, exist_ok=True)
        self._started = True
        self._thread = threading.Thread(
            target=self._consumer_loop, name="daq-writer", daemon=True
        )
        self._thread.start()

    def push(self, sample: DaqSample) -> bool:
        """Non-blocking enqueue; drops and counts sample if consumer queue is full."""
        stamped = sample.with_host_timestamp()
        try:
            self._queue.put_nowait(stamped)
            with self._lock:
                self._enqueued += 1
            return True
        except queue.Full:
            with self._lock:
                self._dropped += 1
            return False

    def stop(self, timeout_sec: float = 5.0) -> DaqStats:
        if self._started and self._thread is not None:
            # Block until sentinel is placed so queued samples flush cleanly.
            self._queue.put(None)
            self._thread.join(timeout=timeout_sec)
            self._started = False
            self._thread = None
        return self.stats()

    def stats(self) -> DaqStats:
        with self._lock:
            return DaqStats(
                enqueued=self._enqueued,
                written=self._written,
                dropped=self._dropped,
            )

    def __enter__(self) -> DaqLogger:  # noqa: PYI034
        self.start()
        return self

    def __exit__(self, exc_type: object, exc: object, tb: object) -> None:
        self.stop()

    def _consumer_loop(self) -> None:
        if self._fmt == "csv":
            with self._path.open("w", newline="", encoding="utf-8") as fh:
                writer = csv.writer(fh)
                writer.writerow(CSV_COLUMNS)
                while True:
                    item = self._queue.get()
                    if item is None:
                        break
                    writer.writerow(
                        (
                            item.host_monotonic_ns,
                            item.mcu_timestamp_us,
                            f"{item.pan_deg:.4f}",
                            f"{item.tilt_deg:.4f}",
                            f"{item.pan_err_rad:.6f}",
                            f"{item.tilt_err_rad:.6f}",
                            item.status_flags,
                        )
                    )
                    with self._lock:
                        self._written += 1
        else:
            with self._path.open("wb") as fh:
                while True:
                    item = self._queue.get()
                    if item is None:
                        break
                    fh.write(
                        BINARY_RECORD_STRUCT.pack(
                            item.host_monotonic_ns,
                            item.mcu_timestamp_us,
                            item.pan_deg,
                            item.tilt_deg,
                            item.pan_err_rad,
                            item.tilt_err_rad,
                            item.status_flags,
                        )
                    )
                    with self._lock:
                        self._written += 1
