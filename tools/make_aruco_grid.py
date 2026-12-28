"""Generate an A4 landscape coordinate grid with four ArUco corner markers.

Print at 100% / Actual size. Marker centres in grid coordinates (mm):
  ID 0 -> (20, 20)      top-left
  ID 1 -> (260, 20)     top-right
  ID 2 -> (260, 170)    bottom-right
  ID 3 -> (20, 170)     bottom-left
"""

from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np

DPI = 300
MM_PER_INCH = 25.4
PAGE_W_MM = 297.0
PAGE_H_MM = 210.0
GRID_X_MM = 8.5
GRID_Y_MM = 10.0
GRID_W_MM = 280.0
GRID_H_MM = 190.0
CELL_MM = 10.0

MARKER_SIZE_MM = 30.0
QUIET_ZONE_MM = 4.0
MARKERS = [
    (0, 20.0, 20.0),
    (1, 260.0, 20.0),
    (2, 260.0, 170.0),
    (3, 20.0, 170.0),
]


def mm(value: float) -> int:
    return int(round(value * DPI / MM_PER_INCH))


def put_text(
    img: np.ndarray,
    text: str,
    x_mm: float,
    y_mm: float,
    scale: float = 0.7,
    thickness: int = 2,
    anchor: str = "lt",
) -> None:
    """Small text helper; anchor only supports lt/mt/rt/mb/rm/cm approximately."""
    font = cv2.FONT_HERSHEY_SIMPLEX
    (tw, th), _ = cv2.getTextSize(text, font, scale, thickness)
    x, y = mm(x_mm), mm(y_mm)
    if anchor[0] == "m":
        x -= tw // 2
    elif anchor[0] == "r":
        x -= tw
    if anchor[1] == "t":
        y += th
    elif anchor[1] == "m":
        y += th // 2
    cv2.putText(img, text, (x, y), font, scale, (0, 0, 0), thickness, cv2.LINE_AA)


def draw_grid(img: np.ndarray) -> None:
    x0, y0 = mm(GRID_X_MM), mm(GRID_Y_MM)
    x1, y1 = mm(GRID_X_MM + GRID_W_MM), mm(GRID_Y_MM + GRID_H_MM)
    minor = (205, 205, 205)
    major = (135, 135, 135)

    cols = int(round(GRID_W_MM / CELL_MM))
    rows = int(round(GRID_H_MM / CELL_MM))
    for i in range(cols + 1):
        x = mm(GRID_X_MM + i * CELL_MM)
        is_major = (i * CELL_MM) % 50 == 0
        cv2.line(img, (x, y0), (x, y1), major if is_major else minor, 2 if is_major else 1, cv2.LINE_AA)
    for j in range(rows + 1):
        y = mm(GRID_Y_MM + j * CELL_MM)
        is_major = (j * CELL_MM) % 50 == 0
        cv2.line(img, (x0, y), (x1, y), major if is_major else minor, 2 if is_major else 1, cv2.LINE_AA)
    cv2.rectangle(img, (x0, y0), (x1, y1), (0, 0, 0), 3, cv2.LINE_AA)


def draw_labels(img: np.ndarray) -> None:
    for value in (0, 50, 100, 150, 200, 250, 280):
        x = GRID_X_MM + value
        put_text(img, str(value), x, GRID_Y_MM + GRID_H_MM + 2.0, scale=0.65, anchor="mt")
    for value in (0, 50, 100, 150, 190):
        y = GRID_Y_MM + value
        put_text(img, str(value), GRID_X_MM - 2.0, y, scale=0.65, anchor="rm")

    put_text(img, "X (mm)", GRID_X_MM + GRID_W_MM, GRID_Y_MM + GRID_H_MM + 5.2, scale=0.5, anchor="rt")

    put_text(
        img,
        "A4 ArUco grid | 10 mm cells | 280 x 190 mm | IDs 0=TL 1=TR 2=BR 3=BL | print 100%",
        GRID_X_MM,
        1.2,
        scale=0.68,
        thickness=2,
        anchor="lt",
    )

    # 50 mm scale bar.
    bar_y = 7.3
    bar_x0 = GRID_X_MM + 225.0
    bar_x1 = GRID_X_MM + 275.0
    cv2.line(img, (mm(bar_x0), mm(bar_y)), (mm(bar_x1), mm(bar_y)), (0, 0, 0), 3, cv2.LINE_AA)
    for bx in (bar_x0, bar_x1):
        cv2.line(
            img,
            (mm(bx), mm(bar_y - 1.5)),
            (mm(bx), mm(bar_y + 1.5)),
            (0, 0, 0),
            3,
            cv2.LINE_AA,
        )
    put_text(img, "50 mm", (bar_x0 + bar_x1) / 2.0, bar_y - 1.8, scale=0.5, anchor="mb")


def paste_markers(img: np.ndarray) -> None:
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    side_px = mm(MARKER_SIZE_MM)
    quiet_px = mm(QUIET_ZONE_MM)
    mark_px = side_px + 2 * quiet_px
    white = (255, 255, 255)

    for marker_id, cx_mm, cy_mm in MARKERS:
        marker_gray = cv2.aruco.generateImageMarker(dictionary, marker_id, side_px)
        marker_bgr = cv2.cvtColor(marker_gray, cv2.COLOR_GRAY2BGR)

        center_x = mm(GRID_X_MM + cx_mm)
        center_y = mm(GRID_Y_MM + cy_mm)
        quiet_x0 = center_x - mark_px // 2
        quiet_y0 = center_y - mark_px // 2
        quiet_x1 = quiet_x0 + mark_px
        quiet_y1 = quiet_y0 + mark_px

        cv2.rectangle(img, (quiet_x0, quiet_y0), (quiet_x1, quiet_y1), white, -1)
        x0 = center_x - side_px // 2
        y0 = center_y - side_px // 2
        img[y0 : y0 + side_px, x0 : x0 + side_px] = marker_bgr


def main() -> None:
    out_dir = Path(__file__).resolve().parent.parent / "assets"
    out_dir.mkdir(exist_ok=True)

    img = np.full((mm(PAGE_H_MM), mm(PAGE_W_MM), 3), 255, dtype=np.uint8)
    draw_grid(img)
    draw_labels(img)
    paste_markers(img)

    png_path = out_dir / "a4_aruco_grid_280x190.png"
    cv2.imwrite(str(png_path), img)
    print(png_path)


if __name__ == "__main__":
    main()
