import pytest

from sentinel_ai.monitor import RuntimeMonitor


def test_monitor_detects_confidence_drift() -> None:
    mon = RuntimeMonitor(window_size=5, min_confidence_threshold=0.5)
    for lat, conf in [(10.0, 0.8), (12.0, 0.7), (14.0, 0.9)]:
        mon.record(lat, conf)
    snap = mon.snapshot()
    assert snap.count == 3
    assert snap.p50_ms == 12.0
    assert snap.drift_alert is False

    # Inject low-confidence frames to simulate lighting/occlusion drift
    for _ in range(5):
        mon.record(15.0, 0.2)
    snap2 = mon.snapshot()
    assert snap2.drift_alert is True
    assert snap2.mean_confidence == pytest.approx(0.2)
