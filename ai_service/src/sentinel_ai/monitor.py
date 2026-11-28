"""Runtime latency and confidence drift monitor (IN5650 MLOps module)."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass


@dataclass(frozen=True)
class MonitorSnapshot:
    count: int
    p50_ms: float
    p95_ms: float
    mean_confidence: float
    drift_alert: bool


class RuntimeMonitor:
    """Sliding-window tracker for inference latency and detector confidence drift."""

    def __init__(self, window_size: int = 100, min_confidence_threshold: float = 0.45) -> None:
        if window_size <= 0:
            raise ValueError("window_size must be positive")
        self._latencies: deque[float] = deque(maxlen=window_size)
        self._confidences: deque[float] = deque(maxlen=window_size)
        self._min_conf = min_confidence_threshold

    def record(self, latency_ms: float, confidence: float) -> None:
        self._latencies.append(float(latency_ms))
        self._confidences.append(float(confidence))

    def snapshot(self) -> MonitorSnapshot:
        n = len(self._latencies)
        if n == 0:
            return MonitorSnapshot(0, 0.0, 0.0, 0.0, False)
        sorted_lat = sorted(self._latencies)
        p50 = sorted_lat[int(0.50 * (n - 1))]
        p95 = sorted_lat[int(0.95 * (n - 1))]
        mean_conf = sum(self._confidences) / n
        return MonitorSnapshot(
            count=n,
            p50_ms=p50,
            p95_ms=p95,
            mean_confidence=mean_conf,
            drift_alert=mean_conf < self._min_conf,
        )
