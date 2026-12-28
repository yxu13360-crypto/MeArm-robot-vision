"""Generate the 16:9 PC-side technical pipeline diagram for robot-vision.

Run from the project root:
    .\\.venv\\Scripts\\python.exe tools\\make_pc_pipeline_diagram.py

The diagram is a schematic of the implementation in this repository.  The
numbers shown on it come from the current model defaults and CLI options; it
does not open the serial port or move the arm.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFilter, ImageFont

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from mearm_ik import (  # noqa: E402
    MeArmGeometry,
    paper_to_robot,
    solve_paper_ik,
)


ASSETS = ROOT / "assets"
OUT = ASSETS / "pc_tech_pipeline.png"

W, H = 2560, 1440

CN = r"C:\Windows\Fonts\msyh.ttc"
CN_B = r"C:\Windows\Fonts\msyhbd.ttc"
MONO = r"C:\Windows\Fonts\consola.ttf"
MONO_B = r"C:\Windows\Fonts\consolab.ttf"

_font_cache: dict[tuple[str, int], ImageFont.FreeTypeFont] = {}


def font(size: int, bold: bool = False, mono: bool = False) -> ImageFont.FreeTypeFont:
    path = (MONO_B if bold else MONO) if mono else (CN_B if bold else CN)
    key = (path, size)
    if key not in _font_cache:
        _font_cache[key] = ImageFont.truetype(path, size)
    return _font_cache[key]


def rgb(hex_value: str) -> tuple[int, int, int]:
    value = hex_value.lstrip("#")
    return tuple(int(value[i : i + 2], 16) for i in (0, 2, 4))  # type: ignore[return-value]


def mix(c1: tuple[int, int, int], c2: tuple[int, int, int], t: float) -> tuple[int, int, int]:
    return tuple(round(a + (b - a) * t) for a, b in zip(c1, c2))  # type: ignore[return-value]


INK = rgb("#10243A")
MUTED = rgb("#61758A")
LINE = rgb("#DDE8F2")
WHITE = rgb("#FFFFFF")
NAVY = rgb("#0F2238")
NAVY_2 = rgb("#17314B")
BLUE = rgb("#2563EB")
TEAL = rgb("#0E7490")
GREEN = rgb("#15803D")
ORANGE = rgb("#B45309")
VIOLET = rgb("#5145CD")


def text_width(draw: ImageDraw.ImageDraw, text: str, f: ImageFont.FreeTypeFont) -> float:
    return float(draw.textlength(text, font=f))


def dotted_grid(
    draw: ImageDraw.ImageDraw,
    box: tuple[int, int, int, int],
    step: int,
    color: tuple[int, int, int],
    radius: int = 2,
) -> None:
    """Very subtle dot field inside the given half-open box."""
    x0, y0, x1, y1 = box
    for yy in range(y0 + step // 2, y1, step):
        for xx in range(x0 + step // 2, x1, step):
            draw.ellipse((xx - radius, yy - radius, xx + radius, yy + radius), fill=color)


def rounded_tile(tile: Image.Image, radius: int = 20) -> Image.Image:
    mask = Image.new("L", tile.size, 0)
    ImageDraw.Draw(mask).rounded_rectangle((0, 0, tile.width, tile.height), radius=radius, fill=255)
    out = tile.copy()
    out.putalpha(mask)
    return out


def arrow(
    draw: ImageDraw.ImageDraw,
    start: tuple[float, float],
    end: tuple[float, float],
    fill: tuple[int, int, int],
    width: int = 4,
    head: int = 13,
) -> None:
    draw.line([start, end], fill=fill, width=width)
    ang = math.atan2(end[1] - start[1], end[0] - start[0])
    left = (end[0] - head * math.cos(ang - 0.52), end[1] - head * math.sin(ang - 0.52))
    right = (end[0] - head * math.cos(ang + 0.52), end[1] - head * math.sin(ang + 0.52))
    draw.polygon([end, left, right], fill=fill)


def make_background() -> Image.Image:
    bg = Image.new("RGBA", (W, H))
    top = rgb("#F8FBFF")
    bottom = rgb("#EAF2FA")
    d = ImageDraw.Draw(bg)
    for y in range(H):
        t = y / (H - 1)
        d.line([(0, y), (W, y)], fill=mix(top, bottom, t))

    # Soft, out-of-focus colour fields; kept faint so the diagram stays quiet.
    decor = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    dd = ImageDraw.Draw(decor)
    dd.ellipse((W - 650, -360, W + 260, 500), fill=(59, 130, 246, 22))
    dd.ellipse((-360, H - 560, 570, H + 300), fill=(14, 165, 233, 16))
    dd.ellipse((W - 580, H - 360, W + 260, H + 280), fill=(99, 102, 241, 13))
    decor = decor.filter(ImageFilter.GaussianBlur(110))
    bg = Image.alpha_composite(bg, decor)
    return bg


def add_shadow(
    canvas: Image.Image,
    box: tuple[int, int, int, int],
    radius: int,
    blur: int = 20,
    dy: int = 10,
    alpha: int = 30,
) -> None:
    layer = Image.new("RGBA", canvas.size, (0, 0, 0, 0))
    ImageDraw.Draw(layer).rounded_rectangle(
        (box[0], box[1] + dy, box[2], box[3] + dy),
        radius=radius,
        fill=(20, 55, 90, alpha),
    )
    layer = layer.filter(ImageFilter.GaussianBlur(blur))
    canvas.alpha_composite(layer)


def draw_cube_iso(
    draw: ImageDraw.ImageDraw,
    x: int,
    y: int,
    size: int,
    base: tuple[int, int, int],
    top: tuple[int, int, int],
    side: tuple[int, int, int],
) -> None:
    depth = max(5, int(size * 0.34))
    draw.polygon(
        [(x, y), (x + depth, y - depth), (x + size + depth, y - depth), (x + size, y)],
        fill=top,
    )
    draw.polygon(
        [
            (x + size, y),
            (x + size + depth, y - depth),
            (x + size + depth, y + size - depth),
            (x + size, y + size),
        ],
        fill=side,
    )
    draw.rounded_rectangle((x, y, x + size, y + size), radius=max(3, size // 12), fill=base)


def stage1_tile(vw: int, vh: int) -> Image.Image:
    tile = Image.new("RGBA", (vw, vh), rgb("#0E2035"))
    d = ImageDraw.Draw(tile)
    dotted_grid(d, (0, 0, vw, vh), 26, rgb("#18324B"), radius=1)

    # Phone / camera source.
    d.rounded_rectangle((25, 21, 137, 233), radius=20, fill=rgb("#193650"), outline=rgb("#527392"), width=2)
    d.rounded_rectangle((35, 39, 127, 224), radius=11, fill=rgb("#F2F8FF"))
    d.rounded_rectangle((65, 27, 97, 37), radius=5, fill=rgb("#0E2035"))
    d.ellipse((110, 29, 118, 37), fill=rgb("#6B9CC5"))

    # Tiny live camera view inside the phone: paper grid and three coloured cubes.
    d.ellipse((46, 51, 53, 58), fill=rgb("#EF4444"))
    d.text((58, 46), "LIVE", font=font(11, True, True), fill=rgb("#B91C1C"))
    d.text((120, 46), "RTSP", font=font(11, False, True), fill=rgb("#4C6F90"), anchor="ra")
    for gy in range(70, 213, 16):
        d.line([(44, gy), (119, gy)], fill=rgb("#D5E5F3"), width=1)
    for gx in range(46, 121, 15):
        d.line([(gx, 69), (gx, 213)], fill=rgb("#D5E5F3"), width=1)
    d.rounded_rectangle((50, 88, 70, 108), radius=4, fill=rgb("#EF4444"))
    d.rounded_rectangle((95, 117, 112, 134), radius=4, fill=rgb("#3B82F6"))
    d.rounded_rectangle((62, 160, 86, 184), radius=5, fill=rgb("#22C55E"))
    d.line((68, 152, 80, 152), fill=rgb("#0E7490"), width=2)
    d.line((68, 152, 68, 160), fill=rgb("#0E7490"), width=2)
    d.line((80, 152, 80, 160), fill=rgb("#0E7490"), width=2)

    # Signal arrow toward the PC frame cards.
    arrow(d, (142, 128), (169, 128), rgb("#4CCEDF"), width=3, head=9)

    # RTSP live badge and the OpenCV call used by the capture code.
    d.rounded_rectangle((168, 25, 321, 56), radius=16, fill=rgb("#103749"), outline=rgb("#1B8EA1"), width=2)
    d.ellipse((181, 36, 190, 45), fill=rgb("#35D7B6"))
    d.text((198, 30), "RTSP  ·  LIVE", font=font(17, True, True), fill=rgb("#B4F4ED"))
    d.text((169, 69), "cv2.VideoCapture", font=font(21, False, True), fill=rgb("#D7E9FA"))

    # A small stack of frames: older frames sit behind, the newest is on top.
    for index in range(3):
        fx = 171 + index * 8
        fy = 107 + index * 7
        fill = rgb("#142B43") if index < 2 else rgb("#17344E")
        outline = rgb("#294863") if index < 2 else rgb("#3B6B8E")
        d.rounded_rectangle((fx, fy, fx + 182, fy + 101), radius=12, fill=fill, outline=outline, width=2)
    d.rounded_rectangle((189, 137, 205, 153), radius=4, fill=rgb("#EF4444"))
    d.rounded_rectangle((228, 128, 247, 147), radius=5, fill=rgb("#22C55E"))
    d.rounded_rectangle((263, 142, 280, 159), radius=4, fill=rgb("#3B82F6"))
    d.ellipse((198, 204, 205, 211), fill=rgb("#35D7B6"))
    d.text((211, 199), "latest frame", font=font(15, False, True), fill=rgb("#B8D2E6"))
    return rounded_tile(tile)


def make_paper_crop() -> Image.Image:
    """Crop the printed 280 x 190 mm ArUco sheet from the existing asset."""
    source = Image.open(ASSETS / "a4_aruco_grid_280x190.png").convert("RGB")
    return source.crop((98, 116, 3410, 2366))


def stage2_tile(vw: int, vh: int) -> Image.Image:
    tile = Image.new("RGBA", (vw, vh), rgb("#E4F3F8"))
    d = ImageDraw.Draw(tile)
    # Decorative faint dots in the aqua background.
    dotted_grid(d, (0, 0, vw, vh), 30, rgb("#D2EAF2"), radius=2)

    pw, ph = 322, 220
    px, py = (vw - pw) // 2, 16
    d.rounded_rectangle((px + 4, py + 6, px + pw + 4, py + ph + 6), radius=12, fill=rgb("#BBD9E4"))
    paper = make_paper_crop().resize((pw, ph), Image.Resampling.LANCZOS).convert("RGBA")
    mask = Image.new("L", (pw, ph), 0)
    ImageDraw.Draw(mask).rounded_rectangle((0, 0, pw, ph), radius=9, fill=255)
    paper.putalpha(mask)
    tile.alpha_composite(paper, (px, py))

    # Detection overlay: mark the four marker centres and their IDs.
    # Source-pixel centres were measured directly on the existing grid asset.
    centers = {
        0: (336.5, 353.5),
        1: (3170.5, 353.5),
        2: (3170.5, 2125.5),
        3: (336.5, 2125.5),
    }
    sx = pw / (3410 - 98)
    sy = ph / (2366 - 116)
    for marker_id, (mx, my) in centers.items():
        cx = px + (mx - 98) * sx
        cy = py + (my - 116) * sy
        d.rounded_rectangle(
            (cx - 21, cy - 21, cx + 21, cy + 21),
            radius=5,
            outline=rgb("#0B8FA8"),
            width=2,
        )
        bx, by = int(cx) - 26, int(cy) - 34
        d.rounded_rectangle((bx, by, bx + 22, by + 19), radius=6, fill=rgb("#0E7490"))
        d.text((bx + 11, by + 9), str(marker_id), font=font(13, True, True), fill=WHITE, anchor="mm")

    # A compact formula badge over an empty part of the paper.
    d.rounded_rectangle((188, 186, 311, 216), radius=10, fill=rgb("#FFFFFF"), outline=rgb("#9BCFDD"), width=2)
    d.text((249, 201), "H → 纸面 mm", font=font(17, True), fill=TEAL, anchor="mm")
    return rounded_tile(tile)


def stage3_tile(vw: int, vh: int) -> Image.Image:
    tile = Image.new("RGBA", (vw, vh), rgb("#0E2035"))
    d = ImageDraw.Draw(tile)
    dotted_grid(d, (0, 0, vw, vh), 27, rgb("#173149"), radius=1)

    # Top strip: what the vision code does, plus the mm output label.
    d.rounded_rectangle((18, 16, 236, 46), radius=15, fill=rgb("#143650"), outline=rgb("#2A4E6C"), width=1)
    d.text((127, 31), "HSV 分割 → 轮廓质心", font=font(18, True), fill=rgb("#D4EBFA"), anchor="mm")
    d.rounded_rectangle((251, 16, 389, 46), radius=11, fill=rgb("#F7FBFF"))
    d.text((320, 31), "(xp, yp) mm", font=font(18, True, True), fill=rgb("#15314A"), anchor="mm")

    # Three colour cubes; the green one is the located target.
    draw_cube_iso(d, 32, 119, 57, rgb("#EF4444"), rgb("#FCA5A5"), rgb("#B91C1C"))
    draw_cube_iso(d, 162, 102, 69, rgb("#22C55E"), rgb("#86EFAC"), rgb("#15803D"))
    draw_cube_iso(d, 290, 134, 50, rgb("#3B82F6"), rgb("#93C5FD"), rgb("#1D4ED8"))
    d.text((83, 184), "R", font=font(16, True, True), fill=rgb("#FCA5A5"), anchor="mm")
    d.text((244, 184), "G", font=font(16, True, True), fill=rgb("#86EFAC"), anchor="mm")
    d.text((332, 194), "B", font=font(16, True, True), fill=rgb("#93C5FD"), anchor="mm")

    # Mint corner brackets and crosshair around the green target.
    ret = rgb("#93F5B4")
    rx0, ry0, rx1, ry1, arm = 151, 64, 261, 183, 17
    for px, py, sx, sy in ((rx0, ry0, 1, 1), (rx1, ry0, -1, 1), (rx0, ry1, 1, -1), (rx1, ry1, -1, -1)):
        d.line([(px, py), (px + sx * arm, py)], fill=ret, width=3)
        d.line([(px, py), (px, py + sy * arm)], fill=ret, width=3)
    gcx, gcy = 162 + 34, 102 + 34
    d.ellipse((gcx - 7, gcy - 7, gcx + 7, gcy + 7), outline=rgb("#E9FFF0"), width=2)
    d.line((gcx - 15, gcy, gcx + 15, gcy), fill=rgb("#E9FFF0"), width=2)
    d.line((gcx, gcy - 15, gcx, gcy + 15), fill=rgb("#E9FFF0"), width=2)
    # Leader from the coordinate badge to the target box.
    d.line((279, 48, 274, 63), fill=ret, width=2)
    d.ellipse((270, 60, 280, 70), fill=ret)

    return rounded_tile(tile)


def stage4_tile(vw: int, vh: int) -> Image.Image:
    tile = Image.new("RGBA", (vw, vh), rgb("#FFF8EC"))
    d = ImageDraw.Draw(tile)
    dotted_grid(d, (0, 0, vw, vh), 30, rgb("#F4E6CF"), radius=2)

    # Badge.
    d.rounded_rectangle((16, 13, 230, 45), radius=15, fill=rgb("#FFE8C3"), outline=rgb("#F0D3A7"), width=1)
    d.text((123, 29), "逆运动学  ·  elbow-up", font=font(18, True), fill=rgb("#94510B"), anchor="mm")
    # The base rotation used by the servo mapping is atan2(yr, xr); xr/yr are
    # defined by the coordinate-conversion bullet below the sketch.
    d.text((389, 58), "θ = atan2(yr, xr)", font=font(15, False, True), fill=rgb("#A18560"), anchor="ra")

    # Real geometry values, drawn small as an illustrative radial-plane sketch.
    geom = MeArmGeometry()
    calibration_pt = (134.5, 32.4, 10.0)  # the documented green example
    sol, _servos = solve_paper_ik(*calibration_pt, geometry=geom)
    assert sol.reachable
    angles = sol.geometric_deg()
    assert angles is not None
    _base_deg, a1_deg, a2_deg = angles
    a1, a2 = math.radians(a1_deg), math.radians(a2_deg)
    xr, yr, zr = paper_to_robot(*calibration_pt)
    r_horiz = math.hypot(xr, yr)

    scale = 0.95
    table_y = 216.0
    shoulder_x = 100.0
    shoulder_y = table_y - geom.shoulder_height * scale
    elbow_x = shoulder_x + geom.L1 * math.cos(a1) * scale
    elbow_y = shoulder_y - geom.L1 * math.sin(a1) * scale
    wrist_x = shoulder_x + geom.L1 * math.cos(a1) * scale + geom.L2 * math.sin(a2) * scale
    wrist_y = shoulder_y - geom.L1 * math.sin(a1) * scale + geom.L2 * math.cos(a2) * scale
    target_x = shoulder_x + (r_horiz - geom.L3a) * scale
    target_y = table_y - zr * scale

    # Tabletop.
    d.line((22, table_y, vw - 20, table_y), fill=rgb("#B89C73"), width=2)
    for hx in range(28, vw - 16, 16):
        d.line((hx + 5, table_y + 4, hx, table_y + 9), fill=rgb("#DCC8A9"), width=1)

    # Pedestal / shoulder column.
    d.rounded_rectangle(
        (shoulder_x - 16, shoulder_y + 2, shoulder_x + 16, table_y + 1),
        radius=7,
        fill=rgb("#DCE7F2"),
        outline=rgb("#9BB0C5"),
        width=2,
    )
    d.line((shoulder_x - 8, shoulder_y + 17, shoulder_x + 8, shoulder_y + 17), fill=rgb("#B8C7D7"), width=2)

    # Links.
    arm_blue = rgb("#2563EB")
    arm_orange = rgb("#D97706")
    arm_brown = rgb("#80501F")
    d.line((shoulder_x, shoulder_y, elbow_x, elbow_y), fill=arm_blue, width=10)
    d.line((elbow_x, elbow_y, wrist_x, wrist_y), fill=arm_orange, width=10)
    # Wrist-to-gripper link and two small fingers around the target.
    d.line((wrist_x, wrist_y, target_x - 15, target_y), fill=arm_brown, width=5)
    d.line((target_x - 14, target_y - 12, target_x - 14, target_y - 4), fill=arm_brown, width=4)
    d.line((target_x - 14, target_y + 4, target_x - 14, target_y + 12), fill=arm_brown, width=4)

    # Target cube.
    cube_left = target_x - 10
    cube_top = table_y - 19
    d.rounded_rectangle(
        (cube_left, cube_top, target_x + 10, table_y),
        radius=4,
        fill=rgb("#DDF4E4"),
        outline=rgb("#15803D"),
        width=2,
    )
    # Joints.
    for jx, jy, color, rad in (
        (shoulder_x, shoulder_y, arm_blue, 7),
        (elbow_x, elbow_y, arm_orange, 7),
        (wrist_x, wrist_y, arm_brown, 6),
    ):
        d.ellipse((jx - rad, jy - rad, jx + rad, jy + rad), fill=color, outline=WHITE, width=2)

    # Height dimension H0.
    dim_x = 60
    d.line((dim_x, shoulder_y, dim_x, table_y), fill=rgb("#CDB58F"), width=1)
    d.line((dim_x - 4, shoulder_y, dim_x + 4, shoulder_y), fill=rgb("#CDB58F"), width=1)
    d.line((dim_x - 4, table_y, dim_x + 4, table_y), fill=rgb("#CDB58F"), width=1)
    d.text((dim_x - 8, (shoulder_y + table_y) / 2), "H0=50", font=font(15), fill=rgb("#8B7454"), anchor="rm")

    # Link labels.
    d.text((104, 126), "L1=80", font=font(16, True), fill=arm_blue)
    d.text((219, 150), "L2=80", font=font(16, True), fill=arm_orange)
    d.text((216, 179), "L3b=55", font=font(15, True), fill=arm_brown)
    d.text((291, 151), "目标", font=font(17, True), fill=rgb("#15803D"))
    d.text((291, 178), "(xp, yp)", font=font(14, False, True), fill=rgb("#4B6A57"))

    return rounded_tile(tile)


def stage5_tile(vw: int, vh: int) -> Image.Image:
    tile = Image.new("RGBA", (vw, vh), rgb("#0E2035"))
    d = ImageDraw.Draw(tile)
    dotted_grid(d, (0, 0, vw, vh), 28, rgb("#173149"), radius=1)

    # Tiny terminal chrome.
    for i, color in enumerate(("#F87171", "#FBBF24", "#34D399")):
        cx = 21 + i * 17
        d.ellipse((cx - 5, 16, cx + 5, 26), fill=rgb(color))
    d.text((76, 10), "arm_control.py  →  Arduino UNO", font=font(15, False, True), fill=rgb("#9DB8D0"))
    d.line((16, 42, vw - 16, 42), fill=rgb("#28435D"), width=1)

    # Example commands match the documented green target (134.5, 32.4, 10).
    rows = [("b92", False), ("r162", False), ("f51", False), ("c90", False), ("home", True)]
    top = 53
    for command, is_home in rows:
        d.text((19, top), ">", font=font(18, True, True), fill=rgb("#55738D"))
        d.text((40, top - 1), command, font=font(19, True, True), fill=rgb("#FDE68A") if is_home else rgb("#7DD3FC"))
        d.text((vw - 22, top - 1), "OK", font=font(19, True, True), fill=rgb("#4ADE80"), anchor="ra")
        top += 30

    d.line((18, 203, vw - 18, 203), fill=rgb("#253F58"), width=1)
    d.text((20, 212), "OK = 到位应答  ·  home = 慢速回原位", font=font(16), fill=rgb("#94AFC8"))
    return rounded_tile(tile)


STAGES = [
    {
        "n": "01",
        "title": "采集画面",
        "sub": "手机 RTSP · 后台取最新帧",
        "accent": BLUE,
        "tint": rgb("#E8F0FF"),
        "tile": stage1_tile,
        "bullets": [
            "RTSP 流 → cv2.VideoCapture",
            "后台线程持续抓帧，避免卡顿",
            "只保留最新帧，缓冲 = 1",
            "输出 800 × 600 的 BGR 帧",
        ],
        "out": "最新 BGR 帧：800 × 600",
        "module": "camera_test.py",
    },
    {
        "n": "02",
        "title": "标定纸面",
        "sub": "ArUco 四角 → 单应矩阵 H",
        "accent": TEAL,
        "tint": rgb("#E1F4F8"),
        "tile": stage2_tile,
        "bullets": [
            "每帧检测 ArUco：ID 0–3",
            "连续 5 帧稳定、位移 ≤ 2 px",
            "四点单应 H：像素 → 纸面 mm",
            "纸面坐标：280 × 190 mm",
        ],
        "out": "单应矩阵 H + 稳定标志",
        "module": "aruco_calibration.py",
    },
    {
        "n": "03",
        "title": "识别定位",
        "sub": "HSV 颜色分割 · 轮廓质心",
        "accent": GREEN,
        "tint": rgb("#E4F6EB"),
        "tile": stage3_tile,
        "bullets": [
            "BGR→HSV，三色阈值分割",
            "开闭去噪，轮廓面积 ≥ 700 px²",
            "质心 → H → 纸面坐标 (xp, yp)",
            "落在安全区，连续 3 帧稳定",
        ],
        "out": "候选：颜色 + 坐标 (xp, yp)",
        "module": "color_detect.py",
    },
    {
        "n": "04",
        "title": "规划动作",
        "sub": "坐标变换 · 逆运动学 · 航点",
        "accent": ORANGE,
        "tint": rgb("#FFF1DC"),
        "tile": stage4_tile,
        "bullets": [
            "基座 (140,225)，朝向 −90°",
            "xr=225−yp，yr=140−xp",
            "余弦定理求两杆角，选肘上分支",
            "b=90+θ，r=180−a1，f=15+a2",
            "逐航点校验可达性与关节限位",
        ],
        "out": "PickPlan：航点 + 舵机角",
        "module": "mearm_ik.py + pick_place.py",
    },
    {
        "n": "05",
        "title": "串口执行",
        "sub": "逐关节下发 · 应答 · 回原位",
        "accent": VIOLET,
        "tint": rgb("#ECEAFE"),
        "tile": stage5_tile,
        "bullets": [
            "b / r / f / c + 角度，9600 baud",
            "逐关节发送，等 Arduino 回 OK",
            "夹爪闭合停 0.8 s，打开停 0.5 s",
            "home 慢回：臂先到位，再合爪",
        ],
        "out": "动作完成 → 自动回原位",
        "module": "arm_control.py + mearm_serial.ino",
    },
]


def draw_header(canvas: Image.Image, d: ImageDraw.ImageDraw) -> None:
    # Overline.
    d.rounded_rectangle((72, 55, 99, 79), radius=7, fill=BLUE)
    d.rounded_rectangle((82, 62, 89, 72), radius=3, fill=WHITE)
    d.text((113, 51), "ROBOT VISION  ·  PC 端技术路径", font=font(23, True), fill=BLUE)

    # Main title, with the second half in blue.
    title_x, title_y = 70, 87
    first = "电脑端技术路径："
    second = "从画面到动作"
    f_title = font(66, True)
    d.text((title_x, title_y), first, font=f_title, fill=INK)
    gap = text_width(d, first, f_title)
    d.text((title_x + gap, title_y), second, font=f_title, fill=BLUE)

    d.text(
        (74, 172),
        "手机 RTSP 取帧 → ArUco / HSV 视觉定位 → 逆运动学与轨迹规划 → 串口驱动 MeArm",
        font=font(28),
        fill=MUTED,
    )

    # Top-right stack: what runs on the PC and what the Arduino does.
    pill_text = "PC 上位机  ·  Python + OpenCV"
    f_pill = font(24, True)
    pill_w = int(text_width(d, pill_text, f_pill)) + 68
    pill_x = W - 72 - pill_w
    d.rounded_rectangle((pill_x, 87, W - 72, 143), radius=28, fill=NAVY)
    d.ellipse((pill_x + 25, 108, pill_x + 39, 122), fill=rgb("#34D399"))
    d.text((pill_x + 51, 115), pill_text, font=f_pill, fill=WHITE, anchor="lm")
    d.text(
        (W - 72, 158),
        "Arduino 不参与视觉与规划，只执行关节角指令",
        font=font(22),
        fill=MUTED,
        anchor="ra",
    )


def wrap_fit_bullets(
    draw: ImageDraw.ImageDraw,
    bullets: list[str],
    max_width: float,
    start: int = 26,
    minimum: int = 22,
) -> ImageFont.FreeTypeFont:
    for size in range(start, minimum - 1, -1):
        f = font(size)
        if all(text_width(draw, b, f) <= max_width for b in bullets):
            return f
    widest = max(text_width(draw, b, font(minimum)) for b in bullets)
    raise ValueError(f"bullet text does not fit at {minimum}px: {widest:.1f}px > {max_width:.1f}px")


def draw_cards(canvas: Image.Image, draw: ImageDraw.ImageDraw) -> list[tuple[int, int, int, int]]:
    card_w, card_h, gap, top = 450, 800, 42, 238
    cards: list[tuple[int, int, int, int]] = []
    for index, stage in enumerate(STAGES):
        x = 72 + index * (card_w + gap)
        y = top
        accent = stage["accent"]
        tint = stage["tint"]
        cards.append((x, y, x + card_w, y + card_h))
        add_shadow(canvas, cards[-1], radius=26)

    for index, stage in enumerate(STAGES):
        x, y, right, bottom = cards[index]
        accent = stage["accent"]
        tint = stage["tint"]
        draw.rounded_rectangle((x, y, right, bottom), radius=26, fill=WHITE, outline=LINE, width=2)

        # Number badge + heading block.
        draw.rounded_rectangle((x + 22, y + 22, x + 76, y + 76), radius=16, fill=tint)
        draw.text((x + 49, y + 49), stage["n"], font=font(27, True, True), fill=accent, anchor="mm")
        draw.text((x + 92, y + 23), stage["title"], font=font(37, True), fill=INK)
        draw.text((x + 92, y + 77), stage["sub"], font=font(21), fill=MUTED)

        # Visual panel.
        vx, vy, vw, vh = x + 22, y + 122, 406, 252
        tile = stage["tile"](vw, vh)
        canvas.alpha_composite(tile, (vx, vy))
        if index in (0, 2, 4):
            outline = rgb("#28445F")
        elif index == 1:
            outline = rgb("#BBDDE8")
        else:
            outline = rgb("#ECD8B8")
        draw.rounded_rectangle((vx, vy, vx + vw - 1, vy + vh - 1), radius=20, outline=outline, width=2)

        # Scannable points (four normally, five for the denser planning card).
        bullets = stage["bullets"]
        bf = wrap_fit_bullets(draw, bullets, 386, start=26, minimum=22)
        dense = len(bullets) >= 5
        btop = y + (398 if dense else 404)
        line_step = 40 if dense else 48
        for line_index, text in enumerate(bullets):
            line_top = btop + line_index * line_step
            draw.ellipse((x + 26, line_top + 11, x + 35, line_top + 20), fill=accent)
            draw.text((x + 45, line_top), text, font=bf, fill=rgb("#243C52"))

        # Output strip: what this stage hands to the next stage.
        draw.line((x + 24, y + 616, right - 24, y + 616), fill=rgb("#E5EDF5"), width=2)
        label_w = 68
        draw.rounded_rectangle((x + 24, y + 630, x + 24 + label_w, y + 662), radius=10, fill=tint)
        draw.text((x + 24 + label_w / 2, y + 646), "输出", font=font(19, True), fill=accent, anchor="mm")
        out_f = font(23)
        # All output strings fit comfortably; shrink only if a future edit is too long.
        while text_width(draw, stage["out"], out_f) > 310 and out_f.size > 19:
            out_f = font(out_f.size - 1)
        draw.text((x + 102, y + 646), stage["out"], font=out_f, fill=INK, anchor="lm")

        # Module footer chip.
        module = stage["module"]
        mf = font(18, False, True)
        chip_w = int(text_width(draw, module, mf)) + 52
        chip_x0, chip_y0 = x + 24, bottom - 62
        draw.rounded_rectangle(
            (chip_x0, chip_y0, chip_x0 + chip_w, chip_y0 + 38),
            radius=12,
            fill=rgb("#F3F7FB"),
            outline=rgb("#E2ECF5"),
            width=1,
        )
        draw.ellipse((chip_x0 + 14, chip_y0 + 14, chip_x0 + 23, chip_y0 + 23), fill=accent)
        draw.text((chip_x0 + 32, chip_y0 + 19), module, font=mf, fill=rgb("#415A72"), anchor="lm")

    # Flow arrows in the gaps at the vertical centre of the visuals.
    for i in range(4):
        x1 = cards[i][2] + 6
        x2 = cards[i + 1][0] - 6
        yy = cards[i][1] + 248
        draw.line((x1, yy, x2 - 9, yy), fill=rgb("#8197AE"), width=4)
        draw.polygon([(x2, yy), (x2 - 13, yy - 8), (x2 - 13, yy + 8)], fill=rgb("#8197AE"))
    return cards


def draw_bottom_band(canvas: Image.Image, d: ImageDraw.ImageDraw) -> None:
    top = 1068
    box = (72, top, W - 72, top + 246)
    add_shadow(canvas, box, radius=26, blur=22, dy=10, alpha=36)
    d.rounded_rectangle(box, radius=26, fill=NAVY)

    # ---- Task modes, left-hand column -------------------------------------
    left = 106
    x = left
    d.text((x, top + 18), "TASK MODES", font=font(17, True, True), fill=rgb("#73B7FF"))
    x += int(text_width(d, "TASK MODES", font(17, True, True))) + 14
    d.text((x, top + 15), "任务分支", font=font(24, True), fill=rgb("#F2F7FC"))

    rows = [
        (
            top + 60,
            "分拣抓放",
            rgb("#78B7FF"),
            rgb("#10243A"),
            "--class 单色   |   --order red blue green 按序",
            "取块 → 对应颜色分类盒 → 每次循环自动慢速回原位",
        ),
        (
            top + 144,
            "同色码垛",
            rgb("#FFB45C"),
            rgb("#2A1B08"),
            "--stack red|green|blue：安全区内恰好 2 块，大 X 码到小 X 上",
            "源 / 目标按纸面 X 排序  ·  Z50 分段水平转移  ·  Z30 松爪放置",
        ),
    ]
    for row_top, label, fill, fg, line1, line2 in rows:
        bw, bh = 150, 42
        d.rounded_rectangle((left, row_top, left + bw, row_top + bh), radius=14, fill=fill)
        d.text((left + bw / 2, row_top + bh / 2), label, font=font(23, True), fill=fg, anchor="mm")
        d.text((left + bw + 18, row_top - 3), line1, font=font(23), fill=rgb("#EAF2FA"))
        d.text((left + bw + 18, row_top + 28), line2, font=font(20), fill=rgb("#AFC6DB"))

    # Divider.
    d.line((1484, top + 22, 1484, top + 222), fill=rgb("#2B435C"), width=2)

    # ---- Safety gates, right-hand column ----------------------------------
    right = 1510
    x = right
    d.text((x, top + 18), "SAFETY GATES", font=font(17, True, True), fill=rgb("#FFC46B"))
    x += int(text_width(d, "SAFETY GATES", font(17, True, True))) + 14
    d.text((x, top + 15), "安全护栏", font=font(24, True), fill=rgb("#F2F7FC"))

    tile_gap_x = 14
    tile_gap_y = 16
    tile_w = 460
    tile_h = 68
    right_tiles = [
        ("安全作业区  208 × 51 mm", "X 36–244 mm   ·   Y 32–83 mm"),
        ("IK 限位逐点校验，越界拒绝", "底座 10–170 · 大臂 45–180 · 小臂 10–120"),
        ("默认 dry-run，不打开串口", "加 --execute 才真正下发动作"),
        ("自动慢速回原位", "三个臂关节 5°/s 先到位，再合爪"),
    ]
    for idx, (title, desc) in enumerate(right_tiles):
        col, row = idx % 2, idx // 2
        tx = right + col * (tile_w + tile_gap_x)
        ty = top + 60 + row * (tile_h + tile_gap_y)
        d.rounded_rectangle(
            (tx, ty, tx + tile_w, ty + tile_h),
            radius=13,
            fill=rgb("#17304A"),
            outline=rgb("#2B4762"),
            width=1,
        )
        d.text((tx + 16, ty + 9), title, font=font(21, True), fill=rgb("#E8F1FA"))
        d.text((tx + 16, ty + 39), desc, font=font(17), fill=rgb("#AAC2D8"))


def draw_footer(d: ImageDraw.ImageDraw) -> None:
    d.text((72, 1352), "robot-vision  ·  PC 端技术路径示意", font=font(19), fill=rgb("#6C8197"))
    d.text(
        (W - 72, 1352),
        "视觉 · 几何 · 轨迹规划均在 PC 完成；Arduino 仅执行关节角并应答 OK",
        font=font(19),
        fill=rgb("#6C8197"),
        anchor="ra",
    )


def build() -> Image.Image:
    canvas = make_background()
    d = ImageDraw.Draw(canvas)
    draw_header(canvas, d)
    draw_cards(canvas, d)
    draw_bottom_band(canvas, d)
    draw_footer(d)
    return canvas.convert("RGB")


def main() -> None:
    OUT.parent.mkdir(exist_ok=True)
    image = build()
    image.save(OUT, optimize=True)
    print(f"saved {OUT}  ({image.width} x {image.height})")


if __name__ == "__main__":
    main()
