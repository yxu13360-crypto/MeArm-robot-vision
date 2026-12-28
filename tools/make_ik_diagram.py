"""Generate the IK and coordinate-transform schematics for the current model.

Run from the project root:
    .\\.venv\\Scripts\\python.exe tools\\make_ik_diagram.py
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from mearm_ik import MeArmGeometry, ServoCalibration, paper_to_robot, solve_paper_ik  # noqa: E402


OUT = ROOT / "assets"
OUT.mkdir(exist_ok=True)

CN = r"C:\Windows\Fonts\msyh.ttc"
CN_B = r"C:\Windows\Fonts\msyhbd.ttc"


def font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont:
    return ImageFont.truetype(CN_B if bold else CN, size)


INK = (35, 42, 54)
MUTED = (105, 115, 130)
BLUE = (32, 104, 184)
ORANGE = (218, 111, 32)
GREEN = (35, 135, 70)
RED = (190, 55, 55)
GRID = (210, 216, 225)


def arrow(draw: ImageDraw.ImageDraw, p1, p2, fill, width=4, head=16) -> None:
    draw.line([p1, p2], fill=fill, width=width)
    angle = math.atan2(p2[1] - p1[1], p2[0] - p1[0])
    for side in (-1, 1):
        a = angle + side * 0.45
        q = (p2[0] - head * math.cos(a), p2[1] - head * math.sin(a))
        draw.line([p2, q], fill=fill, width=width)


def dashed(draw: ImageDraw.ImageDraw, p1, p2, fill, width=3, dash=14, gap=10) -> None:
    dx, dy = p2[0] - p1[0], p2[1] - p1[1]
    dist = math.hypot(dx, dy)
    if dist == 0:
        return
    ux, uy = dx / dist, dy / dist
    t = 0.0
    while t < dist:
        end = min(t + dash, dist)
        draw.line(
            [(p1[0] + ux * t, p1[1] + uy * t), (p1[0] + ux * end, p1[1] + uy * end)],
            fill=fill,
            width=width,
        )
        t += dash + gap


def label(draw, xy, text, size=26, fill=INK, bold=False, anchor="la", bg=None, pad=4):
    f = font(size, bold)
    box = draw.textbbox(xy, text, font=f, anchor=anchor)
    if bg is not None:
        draw.rounded_rectangle(
            [box[0] - pad, box[1] - pad, box[2] + pad, box[3] + pad],
            radius=6,
            fill=bg,
        )
    draw.text(xy, text, font=f, fill=fill, anchor=anchor)
    return box


def draw_side_view() -> None:
    W, H = 1850, 1100
    img = Image.new("RGB", (W, H), (250, 251, 253))
    d = ImageDraw.Draw(img)

    d.text((70, 32), "MeArm 当前逆解几何示意（侧视 / 径向竖直平面）", font=font(42, True), fill=INK)
    d.text((72, 88), "以绿色方块 (134.5, 32.4, 10) 为例；数值与当前程序一致", font=font(24), fill=MUTED)

    # Pixel mapping: radial millimetres -> screen x; height -> screen y.
    x0 = 150.0
    scale = 4.0
    table_y = 900.0

    def P(r: float, z: float):
        return (x0 + r * scale, table_y - z * scale)

    # Tabletop and base axis.
    d.line([(105, table_y), (1060, table_y)], fill=INK, width=5)
    d.text((115, table_y + 12), "桌面 Z = 0", font=font(22), fill=MUTED)
    dashed(d, P(0, -8), P(0, 120), MUTED, width=3)
    d.text((P(0, -8)[0] - 6, 948), "底座旋转轴", font=font(21), fill=MUTED, anchor="ma")

    # Geometry values for the green target at z=10, taken from the current model.
    geom = MeArmGeometry()
    cal = ServoCalibration()
    sol, servos = solve_paper_ik(134.5, 32.4, 10.0, geometry=geom, calibration=cal)
    assert servos is not None
    H0 = geom.shoulder_height
    L1, L2 = geom.L1, geom.L2
    L3a, L3b = geom.L3a, geom.L3b
    z = 10.0
    xr, yr, _ = paper_to_robot(134.5, 32.4, z)
    r = math.hypot(xr, yr)
    base_deg = math.degrees(math.atan2(yr, xr))
    wrist_r_rel = r - (L3a + L3b)
    z_rel = z - H0
    D = math.hypot(wrist_r_rel, z_rel)
    ang_p = math.atan2(z_rel, wrist_r_rel)
    b_angle = math.acos((L1**2 + D**2 - L2**2) / (2 * L1 * D))
    c_angle = math.acos((L1**2 + L2**2 - D**2) / (2 * L1 * L2))
    _base_deg, a1_deg, a2_deg = sol.geometric_deg()  # type: ignore[misc]
    a1 = math.radians(a1_deg)
    a2 = math.radians(a2_deg)

    O = P(L3a, H0)
    E = P(L3a + L1 * math.cos(a1), H0 + L1 * math.sin(a1))
    Wp = P(
        L3a + L1 * math.cos(a1) + L2 * math.sin(a2),
        H0 + L1 * math.sin(a1) - L2 * math.cos(a2),
    )
    G = P(r, z)

    # Reference horizontals.
    dashed(d, (120, O[1]), (1060, O[1]), GRID, width=3)
    dash_label_y = O[1] - 31
    d.text((830, dash_label_y), f"Z = H0 = {H0:.0f}", font=font(22), fill=MUTED, anchor="la")
    dashed(d, (Wp[0] + 20, Wp[1]), (1060, Wp[1]), GRID, width=3)
    # a2 is measured from the downward vertical, positive toward +r.
    dashed(d, E, (E[0], E[1] + 150), (150, 160, 175), width=3)

    # Target cube.
    cube_half = 10.0 * scale
    d.rounded_rectangle(
        [G[0] - cube_half, table_y - 20 * scale, G[0] + cube_half, table_y],
        radius=5,
        fill=(201, 241, 210),
        outline=(35, 135, 70),
        width=4,
    )
    d.text((G[0] - 280, table_y + 36), "绿色方块 (134.5, 32.4, 10)", font=font(22, True), fill=GREEN)

    # Shoulder-to-wrist straight line.
    dashed(d, O, Wp, (120, 125, 140), width=3)
    d.text(((O[0] + Wp[0]) / 2 - 28, (O[1] + Wp[1]) / 2 + 18), f"D = {D:.1f}", font=font(22), fill=MUTED)

    # Links.
    d.line([O, E], fill=BLUE, width=17)
    d.line([E, Wp], fill=ORANGE, width=17)
    d.line([Wp, G], fill=(128, 82, 35), width=11)
    for p, r0, c in ((O, 10, BLUE), (E, 9, ORANGE), (Wp, 8, MUTED), (G, 5, (45, 70, 55))):
        d.ellipse([p[0] - r0, p[1] - r0, p[0] + r0, p[1] + r0], fill=c, outline="white", width=2)

    # Dimension helpers.
    # L3a from base axis to shoulder.
    dashed(d, P(0, H0), P(L3a, H0), MUTED, width=2)
    label(d, (P(0, H0)[0] + 12, P(0, H0)[1] - 44), f"L3a={L3a:g}", 20, MUTED, bg=(250, 251, 253))
    # H0 vertical dimension.
    hx = P(-8, 0)[0] - 32
    arrow(d, (hx, table_y - 20), (hx, O[1] + 20), MUTED, width=2, head=11)
    arrow(d, (hx, O[1] + 20), (hx, table_y - 20), MUTED, width=2, head=11)
    d.text((hx - 10, (table_y + O[1]) / 2), f"H0\n{H0:.0f}", font=font(21), fill=MUTED, anchor="rm", align="center")

    # z_rel dimension.
    zx = 1012.0
    arrow(d, (zx, O[1] + 12), (zx, Wp[1] - 12), MUTED, width=2, head=10)
    arrow(d, (zx, Wp[1] - 12), (zx, O[1] + 12), MUTED, width=2, head=10)
    d.text((zx - 8, (O[1] + Wp[1]) / 2), f"z_rel\n{z_rel:.0f}", font=font(21), fill=MUTED, anchor="rm", align="center")

    # Link labels.
    label(d, (O[0] + 58, O[1] - 112), "L1=80\n大臂", 22, BLUE, True, bg=(250, 251, 253))
    label(d, (E[0] + 112, E[1] - 44), "L2=80\n小臂", 22, ORANGE, True, bg=(250, 251, 253))
    label(d, (Wp[0] + 48, Wp[1] - 43), f"L3b={L3b:g}（腕→夹取点）", 21, (128, 82, 35), bg=(250, 251, 253))

    # Angle wedges. PIL arcs use screen-clockwise degrees: negative = upward.
    def arc(cx, cy, radius, start_deg, end_deg, color, width=3):
        d.arc([cx - radius, cy - radius, cx + radius, cy + radius], start=start_deg, end=end_deg, fill=color, width=width)

    a1_deg = math.degrees(a1)
    a2_label_deg = a2_deg
    angp_deg = math.degrees(ang_p)
    b_deg = math.degrees(b_angle)
    c_deg = math.degrees(c_angle)
    # a1: from horizontal down to upper arm.
    arc(O[0], O[1], 104, 0, a1_deg, BLUE, 4)
    label(d, (O[0] + 132, O[1] - 36), f"a1 = {a1_deg:.1f}°", 23, BLUE, True, bg=(250, 251, 253))
    # ang_p: from horizontal down to shoulder->wrist dashed line.
    arc(O[0], O[1], 64, angp_deg, 0, MUTED, 3)
    label(d, (O[0] + 52, O[1] + 30), f"ang_p = {angp_deg:.1f}°", 21, MUTED, bg=(250, 251, 253))
    # b_angle is a1 .. ang_p.
    label(d, (O[0] + 45, O[1] + 95), f"b = {b_deg:.1f}°", 21, MUTED, bg=(250, 251, 253))
    # a2 near forearm.
    d.arc([E[0] - 95, E[1] - 95, E[0] + 95, E[1] + 95], start=90 - a2_deg, end=90, fill=ORANGE, width=4)
    label(d, (E[0] + 28, E[1] + 78), "a2", 21, ORANGE, True, bg=(250, 251, 253))
    label(d, (Wp[0] + 48, Wp[1] - 190), f"a2 = c + a1 - 90 = {a2_label_deg:.1f}°", 23, ORANGE, True, bg=(250, 251, 253))
    # elbow interior angle c.
    label(d, (E[0] + 28, E[1] + 22), f"c = {c_deg:.1f}° (肘内角)", 22, RED, True, bg=(250, 251, 253))

    # Right information panel.
    px = 1110
    d.rounded_rectangle([px - 24, 135, W - 28, 1060], radius=22, fill=(255, 255, 255), outline=GRID, width=2)
    y = 163
    d.text((px, y), "计算链", font=font(31, True), fill=INK)
    y += 58
    lines = [
        ("1  纸面 → 底座坐标", 24, True, BLUE),
        (f"r = {r:.1f} mm      base_angle = {base_deg:.2f}°", 24, False, INK),
        ("", 10, False, INK),
        ("2  抠掉水平夹爪长度", 24, True, BLUE),
        (f"wrist_r = r - (L3a+L3b) = {r:.1f} - {L3a + L3b:g}", 23, False, INK),
        (f"        = {wrist_r_rel:.1f} mm", 23, False, INK),
        (f"z_rel = z - H0 = 10 - {H0:.0f} = {z_rel:.0f} mm", 23, False, INK),
        (f"D = sqrt(wrist_r² + z_rel²) = {D:.1f} mm", 23, False, INK),
        ("", 10, False, INK),
        ("3  余弦定理解三角形", 24, True, BLUE),
        (f"b = {b_deg:.1f}°   （肩—腕线 与 大臂）", 23, False, INK),
        (f"c = {c_deg:.1f}°   （肘部内角）", 23, False, INK),
        (f"ang_p = atan2(z_rel, wrist_r) = {angp_deg:.1f}°", 23, False, INK),
        ("", 10, False, INK),
        ("4  elbow-up 分支", 24, True, BLUE),
        (f"a1 = ang_p + b = {a1_deg:.1f}°   (向上为正)", 23, False, INK),
        (f"a2 = c + a1 - 90 = {a2_deg:.1f}°", 23, False, INK),
        ("       （从竖直向下起算，向前为正）", 22, False, MUTED),
        ("", 10, False, INK),
        ("5  几何角 → 舵机角", 24, True, BLUE),
        (f"b = 90 + base_angle = {90 + base_deg:.1f}°", 23, False, INK),
        (f"r = 180 - a1 = {180 - a1_deg:.1f}°", 23, False, INK),
        (f"f = {cal.elbow_offset:g} + a2 = {cal.elbow_offset + a2_deg:.1f}°", 23, False, INK),
    ]
    for text, size, bold, color in lines:
        if text:
            d.text((px, y), text, font=font(size, bold), fill=color)
            box = d.textbbox((px, y), text, font=font(size, bold))
            y = box[3] + 10
        else:
            y += size

    # Bottom note.
    d.text(
        (70, 1070),
        "注：a1 从水平起算、向上为正；a2 从竖直向下起算、向前为正；二者是几何角，不是舵机角。",
        font=font(21),
        fill=MUTED,
    )
    img.save(OUT / "ik_geometry_side.png")


def draw_top_view() -> None:
    W, H = 1500, 930
    img = Image.new("RGB", (W, H), (250, 251, 253))
    d = ImageDraw.Draw(img)
    d.text((70, 32), "纸面坐标 → 底座坐标（俯视）", font=font(42, True), fill=INK)
    d.text((72, 88), "纸面 X 向右、Y 向下；底座放在纸面 (140, 225) mm，朝纸面 -Y", font=font(24), fill=MUTED)

    sc = 3.0
    ox, oy = 100.0, 130.0
    d.rectangle([ox, oy, ox + 280 * sc, oy + 190 * sc], fill=(255, 255, 255), outline=INK, width=4)
    for v in range(0, 281, 20):
        d.line([(ox + v * sc, oy), (ox + v * sc, oy + 190 * sc)], fill=(235, 238, 243), width=1)
    for v in range(0, 191, 20):
        d.line([(ox, oy + v * sc), (ox + 280 * sc, oy + v * sc)], fill=(235, 238, 243), width=1)
    d.text((ox + 280 * sc - 90, oy - 34), "纸面 X →", font=font(22), fill=MUTED)
    d.text((ox - 88, oy + 190 * sc - 20), "纸面 Y ↓", font=font(22), fill=MUTED)

    # ArUco corner markers.
    for i, (mx, my) in enumerate(((20, 20), (260, 20), (260, 170), (20, 170))):
        px, py = ox + mx * sc, oy + my * sc
        d.regular_polygon((px, py, 14), 4, rotation=45, fill=(40, 40, 45))
        d.text((px + 15, py - 20), str(i), font=font(20, True), fill=INK)

    def T(x, y):
        return (ox + x * sc, oy + y * sc)

    base = T(140, 225)
    target = T(134.5, 32.4)
    # Robot +X is paper -Y: straight up on this drawing.
    dashed(d, base, T(140, 70), MUTED, width=2, dash=12, gap=8)
    d.text((base[0] + 12, base[1] - 400), "机器人 +X\n(纸面 -Y)", font=font(21), fill=MUTED)
    # Base marker.
    d.ellipse([base[0] - 12, base[1] - 12, base[0] + 12, base[1] + 12], fill=BLUE, outline="white", width=2)
    d.text((base[0] + 20, base[1] + 2), "底座轴 (140, 225)", font=font(23, True), fill=BLUE)

    # Target cube.
    hw = 10 * sc
    d.rectangle([target[0] - hw, target[1] - hw, target[0] + hw, target[1] + hw], fill=(201, 241, 210), outline=GREEN, width=4)
    d.text((target[0] + 36, target[1] - 36), "绿色方块", font=font(22, True), fill=GREEN)
    d.text((target[0] + 36, target[1] - 8), "(134.5, 32.4)", font=font(20), fill=GREEN)

    # Base -> target vector.
    arrow(d, base, target, ORANGE, width=5, head=18)
    mid = ((base[0] + target[0]) / 2, (base[1] + target[1]) / 2)
    d.text((mid[0] - 165, mid[1] + 30), "r = 192.7 mm", font=font(25, True), fill=ORANGE)
    # Small base-angle indication.
    d.arc([base[0] - 120, base[1] - 120, base[0] + 120, base[1] + 120], start=269.0, end=272.36, fill=RED, width=4)
    d.text((base[0] + 22, base[1] - 205), "base_angle = 1.64°", font=font(22), fill=RED)
    d.text((base[0] + 22, base[1] - 173), "(相对机器人 +X)", font=font(19), fill=RED)

    # Formula panel.
    px = 1010
    d.rounded_rectangle([px - 22, 150, W - 28, 880], radius=22, fill=(255, 255, 255), outline=GRID, width=2)
    y = 180
    d.text((px, y), "这只绿色方块的数据", font=font(30, True), fill=INK)
    y += 60
    rows = [
        ("xp = 134.5 mm", INK),
        ("yp = 32.4 mm", INK),
        ("dx = xp - 140 = -5.5", INK),
        ("dy = yp - 225 = -192.6", INK),
        ("", INK),
        ("heading = -90°", INK),
        ("xr = 225 - yp = 192.6", BLUE),
        ("yr = 140 - xp = 5.5", BLUE),
        ("r  = sqrt(xr² + yr²) = 192.7", ORANGE),
        ("base_angle = atan2(yr, xr)", ORANGE),
        ("           = 1.64°", ORANGE),
        ("", INK),
        ("r 是底座轴到目标的水平距离", MUTED),
        ("   不是舵机 r 角度", RED),
        ("base_angle 才是底座需要转的角度", MUTED),
        ("   舵机 b = 90 + base_angle = 91.6°", BLUE),
    ]
    for text, color in rows:
        if text:
            d.text((px, y), text, font=font(24, text.startswith("r 是") or text.startswith("   不是")), fill=color)
            y = d.textbbox((px, y), text, font=font(24))[3] + 11
        else:
            y += 13

    d.text((70, 890), "纸面 Y 轴向下增大；底座在纸面下边缘外 35 mm，所以底座 (140,225) 在图中位于纸面下方。", font=font(21), fill=MUTED)
    img.save(OUT / "ik_paper_to_robot.png")


if __name__ == "__main__":
    draw_side_view()
    draw_top_view()
    print(OUT / "ik_geometry_side.png")
    print(OUT / "ik_paper_to_robot.png")
