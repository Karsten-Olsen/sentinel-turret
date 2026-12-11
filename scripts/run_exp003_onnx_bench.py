"""Reproducible Edge AI benchmark for EXP-003 (TEK5030 W05 & IN5650 MLOps).

Benchmarks the exact YuNet face detector used by Sentinel Turret across:
  1. OpenCV DNN (FaceDetectorYN) — FP32 (227 KB)
  2. OpenCV DNN (FaceDetectorYN) — INT8 (98 KB)
  3. ONNX Runtime (CPUExecutionProvider) — FP32 (227 KB)
  4. ONNX Runtime (CPUExecutionProvider) — INT8 (98 KB)

Uses identical frames captured from the Logitech C922 (or existing calibration PNGs)
and records latency + confidence drift via sentinel_ai.monitor.RuntimeMonitor.
"""

from __future__ import annotations

import argparse
import json
import platform
import sys
import time
import urllib.request
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
AI_SRC = REPO_ROOT / "ai_service" / "src"
if str(AI_SRC) not in sys.path:
    sys.path.insert(0, str(AI_SRC))

from sentinel_ai.monitor import RuntimeMonitor

YUNET_FP32_URL = (
    "https://github.com/opencv/opencv_zoo/raw/main/models/"
    "face_detection_yunet/face_detection_yunet_2023mar.onnx"
)
YUNET_INT8_URL = (
    "https://github.com/opencv/opencv_zoo/raw/main/models/"
    "face_detection_yunet/face_detection_yunet_2023mar_int8.onnx"
)


def ensure_model(url: str, dst: Path) -> Path:
    if not dst.exists():
        dst.parent.mkdir(parents=True, exist_ok=True)
        print(f"[download] {dst.name} ...")
        urllib.request.urlretrieve(url, str(dst))  # noqa: S310
    return dst


def capture_eval_frames(
    device: str, count: int, width: int, height: int
) -> tuple[list[np.ndarray], str]:
    """Capture `count` real frames from C922 so all 4 backends see identical images."""
    import cv2  # type: ignore[import-not-found]

    frames: list[np.ndarray] = []
    # OpenCV 5 V4L2 prefers integer index (e.g. 0) over device path string ("/dev/video0").
    cam_src: int | str = int(device.replace("/dev/video", "")) if device.startswith("/dev/video") else device
    cap = cv2.VideoCapture(cam_src, cv2.CAP_V4L2)
    if not cap.isOpened():
        cap = cv2.VideoCapture(device)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    if cap.isOpened():
        for _ in range(10):
            cap.read()
        for _ in range(count):
            ok, frame = cap.read()
            if ok:
                frames.append(cv2.resize(frame, (width, height)))
        cap.release()
        if frames:
            return frames, f"live {device} ({len(frames)} frames @ {width}x{height})"

    # Fallback: load saved PNGs from data/raw/calibration
    calib_dir = REPO_ROOT / "data" / "raw" / "calibration"
    for p in sorted(calib_dir.glob("*.png"))[:count]:
        img = cv2.imread(str(p))
        if img is not None:
            frames.append(cv2.resize(img, (width, height)))
    if frames:
        return frames, f"saved PNGs ({len(frames)} frames @ {width}x{height})"
    raise RuntimeError("No camera frames or saved PNGs available for benchmarking.")


def yunet_ort_top_confidence(outputs: list[np.ndarray]) -> float:
    """Extract top face confidence score from YuNet ONNX Runtime outputs."""
    # YuNet outputs 12 tensors: cls_8, cls_16, cls_32, obj_8, obj_16, obj_32, bbox_*, kps_*
    if len(outputs) >= 6:
        best = 0.0
        for s_idx in range(3):
            cls_scores = np.clip(outputs[s_idx].reshape(-1), 0.0, 1.0)
            obj_scores = np.clip(outputs[3 + s_idx].reshape(-1), 0.0, 1.0)
            if cls_scores.size == obj_scores.size and cls_scores.size > 0:
                score = float(np.max(np.sqrt(cls_scores * obj_scores)))
                if score > best:
                    best = score
        return best
    return 0.0


def bench_opencv_yunet(
    model_path: Path, frames: list[np.ndarray], repeats: int, width: int, height: int
) -> dict[str, object]:
    import cv2  # type: ignore[import-not-found]

    det = cv2.FaceDetectorYN.create(str(model_path), "", (width, height), 0.30, 0.3, 5000)
    det.setInputSize((width, height))
    for i in range(min(10, len(frames))):
        det.detect(frames[i])

    monitor = RuntimeMonitor(window_size=len(frames) * repeats, min_confidence_threshold=0.45)
    t_all0 = time.perf_counter()
    for _ in range(repeats):
        for img in frames:
            t0 = time.perf_counter()
            _, faces = det.detect(img)
            lat_ms = (time.perf_counter() - t0) * 1000.0
            conf = float(np.max(faces[:, 14])) if faces is not None and len(faces) > 0 else 0.0
            monitor.record(lat_ms, conf)
    total_s = time.perf_counter() - t_all0
    snap = monitor.snapshot()
    return {
        "model_kb": round(model_path.stat().st_size / 1024.0, 1),
        "samples": snap.count,
        "p50_ms": round(snap.p50_ms, 2),
        "p95_ms": round(snap.p95_ms, 2),
        "fps": round(snap.count / total_s, 1),
        "mean_confidence": round(snap.mean_confidence, 4),
        "drift_alert": snap.drift_alert,
    }


def bench_onnxruntime(
    model_path: Path, frames: list[np.ndarray], repeats: int
) -> dict[str, object]:
    import onnxruntime as ort  # type: ignore[import-not-found]

    opts = ort.SessionOptions()
    opts.intra_op_num_threads = 4
    opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
    sess = ort.InferenceSession(str(model_path), sess_options=opts, providers=["CPUExecutionProvider"])
    in_name = sess.get_inputs()[0].name

    tensors = [
        np.ascontiguousarray(img.transpose(2, 0, 1)[None, :, :, :], dtype=np.float32)
        for img in frames
    ]
    for i in range(min(10, len(tensors))):
        sess.run(None, {in_name: tensors[i]})

    monitor = RuntimeMonitor(window_size=len(frames) * repeats, min_confidence_threshold=0.45)
    t_all0 = time.perf_counter()
    for _ in range(repeats):
        for x in tensors:
            t0 = time.perf_counter()
            outs = sess.run(None, {in_name: x})
            lat_ms = (time.perf_counter() - t0) * 1000.0
            conf = yunet_ort_top_confidence(outs)
            monitor.record(lat_ms, conf)
    total_s = time.perf_counter() - t_all0
    snap = monitor.snapshot()
    return {
        "model_kb": round(model_path.stat().st_size / 1024.0, 1),
        "samples": snap.count,
        "p50_ms": round(snap.p50_ms, 2),
        "p95_ms": round(snap.p95_ms, 2),
        "fps": round(snap.count / total_s, 1),
        "mean_confidence": round(snap.mean_confidence, 4),
        "drift_alert": snap.drift_alert,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Run EXP-003 ONNX FP32 vs INT8 benchmark")
    parser.add_argument("--device", default="/dev/video0")
    parser.add_argument("--frames", type=int, default=20, help="Unique frames to capture")
    parser.add_argument("--repeats", type=int, default=5, help="Passes per variant (frames*repeats)")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=640)
    args = parser.parse_args()

    model_dir = REPO_ROOT / "data" / "raw" / "models"
    fp32_path = ensure_model(YUNET_FP32_URL, model_dir / "face_detection_yunet_2023mar.onnx")
    int8_path = ensure_model(YUNET_INT8_URL, model_dir / "face_detection_yunet_2023mar_int8.onnx")

    print("Sit in front of the camera for ~2 seconds while capturing eval frames...")
    frames, source_desc = capture_eval_frames(args.device, args.frames, args.width, args.height)
    print(f"[data] {source_desc}")

    results: dict[str, object] = {
        "hardware": f"{platform.machine()} / {platform.system()} ({platform.node()})",
        "source": source_desc,
        "variants": {},
    }
    variants: dict[str, dict[str, object]] = {}

    variants["OpenCV DNN FP32"] = bench_opencv_yunet(
        fp32_path, frames, args.repeats, args.width, args.height
    )
    variants["OpenCV DNN INT8"] = bench_opencv_yunet(
        int8_path, frames, args.repeats, args.width, args.height
    )

    try:
        variants["ONNX Runtime FP32"] = bench_onnxruntime(fp32_path, frames, args.repeats)
        variants["ONNX Runtime INT8"] = bench_onnxruntime(int8_path, frames, args.repeats)
    except ImportError:
        print("[warn] onnxruntime not installed; run `pip install onnxruntime` for ORT benchmarks.")

    # Stress-test RuntimeMonitor drift_alert under severe darkness/blur degradation
    import cv2  # type: ignore[import-not-found]

    degraded = [cv2.GaussianBlur((img * 0.15).astype(np.uint8), (21, 21), 0) for img in frames]
    variants["Drift Stress (Dim+Blur FP32)"] = bench_opencv_yunet(
        fp32_path, degraded, 1, args.width, args.height
    )

    results["variants"] = variants
    print("\n=== EXP-003 Edge AI Benchmark Summary ===")
    for name, m in variants.items():
        print(
            f"  {name:30s} | {m['model_kb']:5.1f} KB | p50={m['p50_ms']:5.2f} ms | "
            f"p95={m['p95_ms']:5.2f} ms | {m['fps']:5.1f} FPS | "
            f"conf={m['mean_confidence']:.4f} | drift={m['drift_alert']}"
        )

    out_json = REPO_ROOT / "data" / "runs" / "exp003_results.json"
    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(json.dumps(results, indent=2) + "\n")
    print(f"[saved] {out_json}")


if __name__ == "__main__":
    main()
