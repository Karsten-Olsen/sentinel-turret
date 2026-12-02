"""Intrinsic chessboard camera calibration (TEK5030 W02/W09, EXP-004).

Reads raw PNG captures from data/raw/calibration/ (saved by scripts/live_preview.py),
filters to a single locked focus_absolute value, solves K + Brown-Conrady distortion
with OpenCV, and writes config/camera_c922.json for C++ and Python consumers.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
from collections import Counter
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
FOCUS_RE = re.compile(r"_focus(\d+)\.png$", re.IGNORECASE)


def parse_focus_from_name(path: Path) -> int | None:
    match = FOCUS_RE.search(path.name)
    return int(match.group(1)) if match else None


def select_images_by_focus(
    image_paths: list[Path], requested_focus: int | None
) -> tuple[list[Path], int | None, dict[int, int]]:
    """Filter images to one locked focus_absolute so focal length stays constant."""
    counts: Counter[int] = Counter()
    for p in image_paths:
        f = parse_focus_from_name(p)
        if f is not None:
            counts[f] += 1

    if not counts:
        return image_paths, requested_focus, {}

    chosen = requested_focus if requested_focus is not None else counts.most_common(1)[0][0]
    filtered = [p for p in image_paths if parse_focus_from_name(p) == chosen]
    return filtered, chosen, dict(counts)


def main() -> None:
    parser = argparse.ArgumentParser(description="Calibrate camera intrinsics from chessboard PNGs")
    parser.add_argument(
        "--images-dir",
        type=Path,
        default=REPO_ROOT / "data" / "raw" / "calibration",
        help="Folder containing captured calibration PNGs",
    )
    parser.add_argument(
        "--cols", type=int, default=7, help="Inner corners horizontally (7 for 8x8 chess board)"
    )
    parser.add_argument(
        "--rows", type=int, default=7, help="Inner corners vertically (7 for 8x8 chess board)"
    )
    parser.add_argument(
        "--square-mm", type=float, default=15.0, help="Physical chessboard square side length (mm)"
    )
    parser.add_argument(
        "--focus",
        type=int,
        default=None,
        help="Filter to a single focus_absolute value (default: most frequent in folder)",
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=REPO_ROOT / "config" / "camera_c922.json",
        help="Output JSON path for calibrated camera parameters",
    )
    args = parser.parse_args()

    import cv2  # type: ignore[import-not-found]
    import numpy as np  # type: ignore[import-not-found]

    all_paths = sorted(args.images_dir.glob("*.png"))
    if not all_paths:
        print(f"No PNG images found in {args.images_dir}", file=sys.stderr)
        sys.exit(1)

    paths, chosen_focus, focus_counts = select_images_by_focus(all_paths, args.focus)
    if len(focus_counts) > 1:
        print(f"[warn] Multiple focus values found in folder: {focus_counts}")
        print(f"[info] Filtering strictly to focus={chosen_focus} ({len(paths)} images)")
    else:
        print(f"[info] Using {len(paths)} images (focus={chosen_focus})")

    pattern = (args.cols, args.rows)
    square_m = args.square_mm / 1000.0
    objp = np.zeros((args.rows * args.cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0 : args.cols, 0 : args.rows].T.reshape(-1, 2) * square_m

    obj_points: list[object] = []
    img_points: list[object] = []
    img_size: tuple[int, int] | None = None
    used_files: list[str] = []

    sb_flags = cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
    for path in paths:
        gray = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            continue
        if img_size is None:
            img_size = (gray.shape[1], gray.shape[0])

        found, corners = cv2.findChessboardCornersSB(gray, pattern, flags=sb_flags)
        if not found:
            # Fallback to classic detector + sub-pixel refinement if SB misses edge contrast.
            found, corners = cv2.findChessboardCorners(
                gray, pattern, flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
            )
            if found:
                criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
                corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)

        if found and corners is not None:
            obj_points.append(objp)
            img_points.append(corners)
            used_files.append(path.name)

    print(f"[info] Detected {args.cols}x{args.rows} chessboard in {len(used_files)}/{len(paths)} frames")
    if len(used_files) < 8 or img_size is None:
        print(
            "[error] Need at least 8 valid chessboard detections for reliable calibration.",
            file=sys.stderr,
        )
        sys.exit(2)

    rms, camera_matrix, dist_coeffs, rvecs, tvecs = cv2.calibrateCamera(
        obj_points, img_points, img_size, None, None
    )

    # Compute per-view reprojection error to spot outlier frames.
    per_view_errs: list[tuple[float, str]] = []
    for obj, img, rvec, tvec, name in zip(obj_points, img_points, rvecs, tvecs, used_files):
        proj, _ = cv2.projectPoints(obj, rvec, tvec, camera_matrix, dist_coeffs)
        diff = np.asarray(img, dtype=np.float64).reshape(-1, 2) - np.asarray(
            proj, dtype=np.float64
        ).reshape(-1, 2)
        err = float(np.sqrt(np.mean(np.sum(diff * diff, axis=1))))
        per_view_errs.append((err, name))
    per_view_errs.sort(reverse=True)

    fx = float(camera_matrix[0, 0])
    fy = float(camera_matrix[1, 1])
    cx = float(camera_matrix[0, 2])
    cy = float(camera_matrix[1, 2])
    d = [float(v) for v in dist_coeffs.ravel()[:5]]
    hfov_deg = 2.0 * math.degrees(math.atan2(img_size[0] / 2.0, fx))
    vfov_deg = 2.0 * math.degrees(math.atan2(img_size[1] / 2.0, fy))

    result = {
        "camera_name": "Logitech C922 Pro Stream Webcam",
        "image_width": img_size[0],
        "image_height": img_size[1],
        "focus_absolute": chosen_focus,
        "chessboard_inner_corners": [args.cols, args.rows],
        "square_size_mm": args.square_mm,
        "frames_total": len(paths),
        "frames_used": len(used_files),
        "rms_reprojection_error_px": round(float(rms), 4),
        "intrinsics": {
            "fx": round(fx, 4),
            "fy": round(fy, 4),
            "cx": round(cx, 4),
            "cy": round(cy, 4),
        },
        "distortion_brown_conrady": {
            "k1": round(d[0], 6),
            "k2": round(d[1], 6),
            "p1": round(d[2], 6),
            "p2": round(d[3], 6),
            "k3": round(d[4], 6) if len(d) > 4 else 0.0,
        },
        "fov_deg": {
            "horizontal": round(hfov_deg, 2),
            "vertical": round(vfov_deg, 2),
        },
    }

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")

    print("\n=== Calibration Summary ===")
    print(f"RMS reprojection error : {rms:.4f} px  (target < 0.50 px)")
    print(f"K intrinsics           : fx={fx:.2f}, fy={fy:.2f}, cx={cx:.2f}, cy={cy:.2f}")
    print(f"Distortion (k1,k2,p1,p2,k3): {[round(x, 5) for x in d]}")
    print(f"Field of View          : {hfov_deg:.1f} deg (H) x {vfov_deg:.1f} deg (V)")
    print(f"Worst 3 frames (px)    : {[(round(e, 3), n) for e, n in per_view_errs[:3]]}")
    print(f"Saved -> {args.out}")


if __name__ == "__main__":
    main()
