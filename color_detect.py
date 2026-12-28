"""Detect red/green/blue objects and convert their centres to paper mm.

Default: recalculate the pixel-to-paper homography on every frame from the four
ArUco markers printed on the A4 grid.  The camera may move, rotate or change
height as long as all four markers and the objects stay in view.

Examples
--------
python color_detect.py --image snapshots/objects.jpg
python color_detect.py --source 0
python color_detect.py --source "rtsp://<user>:<password>@<phone-ip>:8554/live"
python color_detect.py --image test.png --no-gui
"""

from __future__ import annotations

import argparse
import sys
import time
from dataclasses import replace
from pathlib import Path

import cv2
import numpy as np

from aruco_calibration import (
    PAPER_SIZE_MM,
    ArucoCalibrator,
    ArucoState,
)
from camera_config import CAMERA_SOURCE
from camera_test import LatestFrameCamera, parse_source

WINDOW = "robot-vision color detection"
MASK_WINDOW = "robot-vision mask"
SNAPSHOT_DIR = Path(__file__).resolve().parent / "snapshots"

# OpenCV uses BGR for drawing; names are the reported class labels.
CLASS_COLORS = {
    "red": (0, 0, 255),
    "green": (0, 255, 0),
    "blue": (255, 0, 0),
}

# HSV ranges. Red wraps around 0/180, so it uses two ranges.
HSV_RANGES = {
    "red": [((0, 80, 50), (10, 255, 255)), ((170, 80, 50), (180, 255, 255))],
    "green": [((35, 80, 50), (85, 255, 255))],
    "blue": [((90, 80, 50), (130, 255, 255))],
}


def build_mask(hsv: np.ndarray, color: str) -> np.ndarray:
    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
    for lower, upper in HSV_RANGES[color]:
        part = cv2.inRange(hsv, np.array(lower), np.array(upper))
        mask = cv2.bitwise_or(mask, part)

    kernel = np.ones((5, 5), dtype=np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    return mask


def detect_objects(
    frame: np.ndarray,
    min_area: float = 800.0,
    max_area: float = 300000.0,
) -> tuple[list[dict], np.ndarray]:
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    combined_mask = np.zeros(frame.shape[:2], dtype=np.uint8)
    detections: list[dict] = []

    for color in ("red", "green", "blue"):
        mask = build_mask(hsv, color)
        combined_mask = cv2.bitwise_or(combined_mask, mask)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            area = float(cv2.contourArea(contour))
            if area < min_area or area > max_area:
                continue

            moments = cv2.moments(contour)
            if moments["m00"] <= 0:
                continue
            cx = moments["m10"] / moments["m00"]
            cy = moments["m01"] / moments["m00"]
            x, y, w, h = cv2.boundingRect(contour)

            perimeter = cv2.arcLength(contour, True)
            circularity = 4.0 * np.pi * area / (perimeter * perimeter) if perimeter > 0 else 0.0
            detections.append(
                {
                    "class": color,
                    "area": area,
                    "center": (float(cx), float(cy)),
                    "bbox": (int(x), int(y), int(w), int(h)),
                    "circularity": float(circularity),
                }
            )

    # Largest objects first; useful when deciding what to pick next.
    detections.sort(key=lambda d: d["area"], reverse=True)
    return detections, combined_mask


def filter_by_paper(
    detections: list[dict],
    h: np.ndarray | None,
    paper_size: tuple[float, float] | None,
) -> list[dict]:
    """Drop detections whose centre lies outside the calibrated paper area."""
    if h is None or paper_size is None:
        return detections
    width_mm, height_mm = paper_size
    kept: list[dict] = []
    for det in detections:
        cx, cy = det["center"]
        px, py = pixel_to_paper(h, cx, cy)
        if 0.0 <= px <= width_mm and 0.0 <= py <= height_mm:
            kept.append(det)
    return kept


def pixel_to_paper(h: np.ndarray, x: float, y: float) -> tuple[float, float]:
    p = h @ np.array([x, y, 1.0])
    return float(p[0] / p[2]), float(p[1] / p[2])


def annotate(
    frame: np.ndarray,
    detections: list[dict],
    h: np.ndarray | None,
    aruco_state: ArucoState | None = None,
) -> np.ndarray:
    canvas = frame.copy()

    if aruco_state is not None:
        for marker_id, (cx, cy) in aruco_state.centers.items():
            cv2.drawMarker(
                canvas,
                (int(round(cx)), int(round(cy))),
                (0, 255, 255),
                cv2.MARKER_CROSS,
                20,
                2,
            )
            cv2.putText(
                canvas,
                f"ID {marker_id}",
                (int(round(cx)) + 8, int(round(cy)) - 8),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (0, 255, 255),
                2,
                cv2.LINE_AA,
            )

    for det in detections:
        cls = det["class"]
        cx, cy = det["center"]
        x, y, w, h_box = det["bbox"]
        color = CLASS_COLORS[cls]

        cv2.rectangle(canvas, (x, y), (x + w, y + h_box), color, 2)
        cv2.drawMarker(canvas, (int(cx), int(cy)), color, cv2.MARKER_CROSS, 18, 2)

        label = f"{cls} {det['area']:.0f}px"
        if h is not None:
            px, py = pixel_to_paper(h, cx, cy)
            label = f"{cls} ({px:.1f}, {py:.1f}) mm"
        cv2.putText(
            canvas,
            label,
            (x, max(22, y - 8)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            color,
            2,
            cv2.LINE_AA,
        )

    status = aruco_state.message if aruco_state is not None else "ArUco: searching"
    cv2.putText(
        canvas,
        f"objects: {len(detections)} | {status} | s=save q=quit | mask: {'on' if SHOW_MASK else 'off'}",
        (12, 28),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        (0, 255, 255),
        2,
        cv2.LINE_AA,
    )
    return canvas


SHOW_MASK = False


def main() -> int:
    global SHOW_MASK

    parser = argparse.ArgumentParser(description="Detect red/green/blue objects")
    parser.add_argument("--image", help="Still image path")
    parser.add_argument("--source", default=None, help="Camera index or RTSP/HTTP URL")
    parser.add_argument("--min-area", type=float, default=800.0, help="Minimum blob area in pixels")
    parser.add_argument("--max-area", type=float, default=300000.0, help="Maximum blob area in pixels")
    parser.add_argument("--no-gui", action="store_true", help="Save annotated image and exit")
    parser.add_argument(
        "--output",
        default="snapshots/detect_result.jpg",
        help="Output path for --no-gui",
    )
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--stable-frames", type=int, default=5, help="ArUco stability frames")
    parser.add_argument("--max-shift-px", type=float, default=2.0, help="Max marker shift for stability")
    args = parser.parse_args()

    if args.image is None and args.source is None:
        args.source = CAMERA_SOURCE

    if bool(args.image) == bool(args.source):
        print("ERROR: give exactly one of --image or --source", file=sys.stderr)
        return 2

    calibrator = ArucoCalibrator(
        stable_frames=args.stable_frames,
        max_center_shift_px=args.max_shift_px,
    )
    print(f"Using per-frame ArUco calibration ({calibrator.stable_frames} stable frames)")

    camera: LatestFrameCamera | None = None
    if args.image:
        frame = cv2.imread(args.image)
        if frame is None:
            print(f"ERROR: cannot read image: {args.image}", file=sys.stderr)
            return 1

        aruco_state = calibrator.update(frame)
        h = aruco_state.h
        paper_size = PAPER_SIZE_MM if h is not None else None
        if h is not None:
            aruco_state = replace(
                aruco_state,
                stable=True,
                message="ArUco: 4/4 detected",
            )
        print(f"{aruco_state.message}; markers={sorted(aruco_state.centers)}")

        detections, mask = detect_objects(frame, args.min_area, args.max_area)
        detections = filter_by_paper(detections, h, paper_size)
        for det in detections:
            cx, cy = det["center"]
            extra = ""
            if h is not None:
                px, py = pixel_to_paper(h, cx, cy)
                extra = f" paper=({px:.2f}, {py:.2f}) mm"
            print(f"{det['class']:5s} center=({cx:.1f}, {cy:.1f}) px{extra}")

        result = annotate(frame, detections, h, aruco_state)
        if args.no_gui:
            out = Path(args.output)
            out.parent.mkdir(exist_ok=True)
            cv2.imwrite(str(out), result)
            print(f"Saved: {out.resolve()}")
            return 0

        cv2.imshow(WINDOW, result)
        if SHOW_MASK:
            cv2.imshow(MASK_WINDOW, mask)
        print("Press any key to close.")
        cv2.waitKey(0)
        cv2.destroyAllWindows()
        return 0

    try:
        camera = LatestFrameCamera(parse_source(args.source), args.width, args.height)
    except RuntimeError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1

    last_seq = -1
    last_print = 0.0
    last_aruco_print = 0.0
    try:
        while True:
            frame, seq = camera.read_latest()
            if frame is None:
                if cv2.waitKey(30) & 0xFF in (ord("q"), 27):
                    break
                continue
            if seq == last_seq:
                if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                    break
                continue
            last_seq = seq

            aruco_state = calibrator.update(frame)
            h = aruco_state.h
            paper_size = PAPER_SIZE_MM if h is not None else None

            detections, mask = detect_objects(frame, args.min_area, args.max_area)
            detections = filter_by_paper(detections, h, paper_size)

            now = time.time()
            if now - last_print > 1.0:
                lines = []
                for det in detections:
                    cx, cy = det["center"]
                    if h is not None:
                        px, py = pixel_to_paper(h, cx, cy)
                        lines.append(f"{det['class']} ({px:.1f},{py:.1f})mm")
                    else:
                        lines.append(f"{det['class']} ({cx:.0f},{cy:.0f})px")
                print(f"[{aruco_state.message}] detections:", " | ".join(lines) if lines else "none")
                last_print = now

            if now - last_aruco_print > 1.0:
                print(
                    f"{aruco_state.message}; markers={sorted(aruco_state.centers)}"
                )
                last_aruco_print = now

            cv2.imshow(WINDOW, annotate(frame, detections, h, aruco_state))
            if SHOW_MASK:
                cv2.imshow(MASK_WINDOW, mask)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key == ord("s"):
                SNAPSHOT_DIR.mkdir(exist_ok=True)
                stamp = time.strftime("%Y%m%d_%H%M%S")
                out = SNAPSHOT_DIR / f"detect_{stamp}.jpg"
                cv2.imwrite(str(out), annotate(frame, detections, h, aruco_state))
                print(f"Saved: {out.resolve()}")
            if key == ord("m"):
                SHOW_MASK = not SHOW_MASK
                if not SHOW_MASK:
                    cv2.destroyWindow(MASK_WINDOW)
    finally:
        if camera is not None:
            camera.release()
        cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
