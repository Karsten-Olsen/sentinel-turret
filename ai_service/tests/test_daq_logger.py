import csv
from pathlib import Path

from sentinel_ai.daq_logger import (
    BINARY_RECORD_STRUCT,
    CSV_COLUMNS,
    DaqLogger,
    DaqSample,
)


def test_daq_logger_csv_roundtrip(tmp_path: Path) -> None:
    out = tmp_path / "telemetry.csv"
    with DaqLogger(out, fmt="csv", queue_capacity=16) as logger:
        for i in range(5):
            ok = logger.push(
                DaqSample(
                    mcu_timestamp_us=10_000 * i,
                    pan_deg=90.0 + i,
                    tilt_deg=85.0 - i,
                    pan_err_rad=0.01 * i,
                    tilt_err_rad=-0.02 * i,
                    status_flags=0,
                )
            )
            assert ok

    stats = logger.stats()
    assert stats.enqueued == 5
    assert stats.written == 5
    assert stats.dropped == 0

    with out.open("r", encoding="utf-8") as fh:
        rows = list(csv.reader(fh))
    assert tuple(rows[0]) == CSV_COLUMNS
    assert len(rows) == 6
    assert int(rows[1][0]) > 0  # host_monotonic_ns populated
    assert int(rows[5][1]) == 40_000


def test_daq_logger_binary_is_smaller_and_decodes(tmp_path: Path) -> None:
    csv_path = tmp_path / "run.csv"
    bin_path = tmp_path / "run.bin"

    samples = [
        DaqSample(
            mcu_timestamp_us=10_000 * i,
            pan_deg=91.25,
            tilt_deg=88.5,
            pan_err_rad=0.05,
            tilt_err_rad=-0.03,
            status_flags=2,
            host_monotonic_ns=1_000_000 + i,
        )
        for i in range(20)
    ]

    with (
        DaqLogger(csv_path, fmt="csv") as csv_log,
        DaqLogger(bin_path, fmt="binary") as bin_log,
    ):
        for s in samples:
            assert csv_log.push(s)
            assert bin_log.push(s)

    raw = bin_path.read_bytes()
    assert len(raw) == 20 * BINARY_RECORD_STRUCT.size
    assert bin_path.stat().st_size < csv_path.stat().st_size

    host_ns, mcu_us, pan, tilt, pan_err, tilt_err, flags = (
        BINARY_RECORD_STRUCT.unpack_from(raw, 0)
    )
    assert host_ns == 1_000_000
    assert mcu_us == 0
    assert abs(pan - 91.25) < 1e-5
    assert abs(tilt - 88.5) < 1e-5
    assert abs(pan_err - 0.05) < 1e-5
    assert abs(tilt_err - (-0.03)) < 1e-5
    assert flags == 2


def test_daq_logger_counts_drops_when_queue_full(tmp_path: Path) -> None:
    out = tmp_path / "overflow.bin"
    # Do not start consumer yet so queue deterministically fills.
    logger = DaqLogger(out, fmt="binary", queue_capacity=2)
    sample = DaqSample(100, 90.0, 90.0, 0.0, 0.0)
    assert logger.push(sample) is True
    assert logger.push(sample) is True
    assert logger.push(sample) is False

    stats = logger.stats()
    assert stats.enqueued == 2
    assert stats.dropped == 1
