"""Draw the suggested MeArm placement and safe workspace on the A4 ArUco grid.

This is only a planning diagram.  The real reachable area must be verified on
the physical arm because servo limits, zero offsets and self-collision matter.

Geometry used for the optimistic annulus:
  L1 = L2 = 80 mm, L3a = 15 mm, L3b = 55 mm, shoulder height = 50 mm.
  Grip height z = 10 mm (middle of a 20 mm cube), base at paper (140, 225) mm.

Run from the project root:
    .\\.venv\\Scripts\\python.exe tools\\suggest_mearm_layout.py
"""

from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent

# Drawing area in paper coordinates (mm).
X_MIN, X_MAX = -90.0, 370.0
Y_MIN, Y_MAX = -40.0, 310.0
SCALE = 2.5  # pixels per mm

PAPER_W, PAPER_H = 280.0, 190.0
BASE_X, BASE_Y = 140.0, 225.0
WORK = (36.0, 32.0, 244.0, 83.0)  # current calibrated safe rectangle (H0=50, pre-grasp Z=30, 10 mm approach)
L1 = L2 = 80.0
L3A, L3B = 15.0, 55.0
H0 = 50.0
GRIP_Z = 10.0
R_INNER = 75.0
# r_arm_max from sqrt((L1+L2)^2 - (H0-GRIP_Z)^2), plus L3A+L3B.
R_OUTER = L3A + L3B + float(np.sqrt((L1 + L2) ** 2 - (H0 - GRIP_Z) ** 2))


def px(x: float, y: float) -> tuple[int, int]:
    return int(round((x - X_MIN) * SCALE)), int(round((y - Y_MIN) * SCALE))


def mm_line(
    img: np.ndarray,
    p0: tuple[float, float],
    p1: tuple[float, float],
    color,
    thickness: int = 1,
) -> None:
    cv2.line(img, px(*p0), px(*p1), color, thickness, cv2.LINE_AA)


def text(
    img: np.ndarray,
    s: str,
    x: float,
    y: float,
    scale: float = 0.6,
    color=(0, 0, 0),
    thickness: int = 2,
    anchor: str = "lt",
) -> None:
    font = cv2.FONT_HERSHEY_SIMPLEX
    (tw, th), _ = cv2.getTextSize(s, font, scale, thickness)
    px_x, px_y = px(x, y)
    if anchor[0] == "m":
        px_x -= tw // 2
    elif anchor[0] == "r":
        px_x -= tw
    if anchor[1] == "t":
        px_y += th
    elif anchor[1] == "m":
        px_y += th // 2
    cv2.putText(img, s, (px_x, px_y), font, scale, color, thickness, cv2.LINE_AA)


def main() -> None:
    width = int(round((X_MAX - X_MIN) * SCALE))
    height = int(round((Y_MAX - Y_MIN) * SCALE))
    img = np.full((height, width, 3), 246, dtype=np.uint8)

    # Optimistic reachable annulus, blended into the background.
    yy, xx = np.mgrid[0:height, 0:width]
    x_mm = xx / SCALE + X_MIN
    y_mm = yy / SCALE + Y_MIN
    r = np.hypot(x_mm - BASE_X, y_mm - BASE_Y)
    annulus = (r >= R_INNER) & (r <= R_OUTER)
    overlay = img.copy()
    overlay[annulus] = (235, 220, 190)
    img = cv2.addWeighted(overlay, 0.65, img, 0.35, 0)

    # Paper grid.
    x0, y0, x1, y1 = 0.0, 0.0, PAPER_W, PAPER_H
    cv2.rectangle(img, px(x0, y0), px(x1, y1), (255, 255, 255), -1)
    for i in range(29):
        gx = i * 10.0
        mm_line(img, (gx, 0), (gx, PAPER_H), (220, 220, 220), 1)
    for j in range(20):
        gy = j * 10.0
        mm_line(img, (0, gy), (PAPER_W, gy), (220, 220, 220), 1)
    cv2.rectangle(img, px(0, 0), px(PAPER_W, PAPER_H), (0, 0, 0), 2)
    for mid, (mx, my) in {0: (20, 20), 1: (260, 20), 2: (260, 170), 3: (20, 170)}.items():
        half = 15.0
        cv2.rectangle(img, px(mx - half, my - half), px(mx + half, my + half), (20, 20, 20), -1)
        text(img, str(mid), mx, my, 0.7, (0, 255, 255), 2, "cm")

    text(img, "A4 grid: 280 x 190 mm", 45, 8, 0.65, (0, 0, 0), 2)
    text(img, "paper X ->", 190, 182, 0.5, (0, 0, 0), 1)
    text(img, "paper Y", 6, 100, 0.5, (0, 0, 0), 1)

    # Reachable area outline.
    cv2.circle(img, px(BASE_X, BASE_Y), int(round(R_OUTER * SCALE)), (255, 150, 0), 2, cv2.LINE_AA)
    cv2.circle(img, px(BASE_X, BASE_Y), int(round(R_INNER * SCALE)), (255, 150, 0), 2, cv2.LINE_AA)

    # Suggested work area.
    wx0, wy0, wx1, wy1 = WORK
    cv2.rectangle(img, px(wx0, wy0), px(wx1, wy1), (0, 160, 0), 3)
    text(img, "safe workspace ~208 x 51 mm (current calibration)", wx0 + 3, wy0 + 4, 0.55, (0, 120, 0), 2)

    # Base and forward arrow.
    cv2.circle(img, px(BASE_X, BASE_Y), int(round(22 * SCALE)), (0, 0, 0), -1)
    text(img, "base", BASE_X, BASE_Y, 0.7, (255, 255, 255), 2, "cm")
    mm_line(img, (BASE_X, BASE_Y - 22), (BASE_X, 160), (0, 0, 255), 3)
    # Arrow head
    p_arrow = px(BASE_X, 160)
    cv2.arrowedLine(img, px(BASE_X, BASE_Y - 22), p_arrow, (0, 0, 255), 3, cv2.LINE_AA, tipLength=0.12)
    text(img, f"base centre: paper ({BASE_X:.0f}, {BASE_Y:.0f}) mm", BASE_X + 28, BASE_Y + 20, 0.55, (0, 0, 0), 2)

    # Bin centres used by pick_place.py (release height is set there).
    for bx, by, label in [(310, 150, "RED"), (-40, 180, "GREEN"), (-40, 110, "BLUE")]:
        cv2.rectangle(img, px(bx - 25, by - 25), px(bx + 25, by + 25), (180, 0, 180), 2)
        text(img, label, bx, by, 0.5, (180, 0, 180), 2, "cm")

    text(
        img,
        f"schematic only: reach annulus ~{R_INNER:.0f}-{R_OUTER:.0f} mm; verify joint limits on the real arm",
        10,
        -26,
        0.62,
        (0, 0, 200),
        2,
    )
    text(
        img,
        "put base 35 mm outside the paper's bottom edge (Y=225), facing the grid; keep bins at the sides",
        10,
        -12,
        0.55,
        (0, 0, 0),
        1,
    )

    out = ROOT / "assets" / "mearm_layout_suggestion.png"
    out.parent.mkdir(exist_ok=True)
    cv2.imwrite(str(out), img)
    print(out)


if __name__ == "__main__":
    main()
