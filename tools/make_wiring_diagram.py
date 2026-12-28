"""Draw a simple MeArm wiring diagram for the serial-control firmware."""

from __future__ import annotations

from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

W, H = 1600, 1000
FONT = r"C:\Windows\Fonts\msyh.ttc"
FONT_BOLD = r"C:\Windows\Fonts\msyhbd.ttc"

SIGNAL = {
    "base": ("D11", (255, 150, 0)),
    "fArm": ("D9", (255, 150, 0)),
    "rArm": ("D10", (255, 150, 0)),
    "claw": ("D6", (255, 150, 0)),
}


def font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont:
    try:
        return ImageFont.truetype(FONT_BOLD if bold else FONT, size)
    except OSError:
        return ImageFont.load_default()


def main() -> None:
    img = Image.new("RGB", (W, H), (250, 250, 250))
    d = ImageDraw.Draw(img)

    title = font(34, True)
    label = font(23)
    small = font(19)
    tiny = font(17)

    d.text((50, 30), "MeArm 接线图：UNO + 4 个舵机 + 外部 5V 电源", font=title, fill=(0, 0, 0))
    d.text((50, 85), "舵机信号线按颜色辨认：橙/黄 = 信号，红 = VCC，棕/黑 = GND；不要只看插头顺序。", font=small, fill=(60, 60, 60))

    # UNO box
    d.rounded_rectangle((60, 160, 500, 890), radius=22, outline=(30, 80, 160), width=5, fill=(235, 245, 255))
    d.text((90, 180), "Arduino UNO", font=label, fill=(20, 60, 130))
    d.text((90, 215), "USB 接电脑；USB 只给 UNO 供电", font=small, fill=(60, 60, 60))

    pin_y = {"D6": 300, "D9": 380, "D10": 460, "D11": 540}
    for pin, y in pin_y.items():
        d.rounded_rectangle((115, y - 26, 230, y + 26), radius=10, fill=(255, 255, 255), outline=(30, 80, 160), width=3)
        d.text((150, y - 16), pin, font=label, fill=(0, 0, 0))

    # UNO GND pin near bottom
    d.rounded_rectangle((115, 760, 230, 812), radius=10, fill=(255, 255, 255), outline=(30, 80, 160), width=3)
    d.text((140, 770), "GND", font=label, fill=(0, 0, 0))

    # I/O labels
    d.text((90, 620), "数字引脚组：", font=small, fill=(60, 60, 60))
    d.text((90, 650), "D6  → claw（夹爪）", font=small, fill=(0, 0, 0))
    d.text((90, 680), "D9  → fArm（前臂/肘）", font=small, fill=(0, 0, 0))
    d.text((90, 710), "D10 → rArm（后臂/肩）", font=small, fill=(0, 0, 0))
    d.text((90, 740), "D11 → base（底座）", font=small, fill=(0, 0, 0))

    # Servo boxes
    servos = [
        ("base", "底座 base", 280),
        ("fArm", "前臂/肘 fArm", 400),
        ("rArm", "后臂/肩 rArm", 520),
        ("claw", "夹爪 claw", 640),
    ]
    for name, title_text, y in servos:
        d.rounded_rectangle((1030, y - 45, 1500, y + 45), radius=15, fill=(255, 255, 255), outline=(100, 100, 100), width=3)
        d.text((1055, y - 35), title_text, font=label, fill=(0, 0, 0))
        d.text((1055, y + 5), "信号(橙)   VCC(红)   GND(棕/黑)", font=tiny, fill=(60, 60, 60))

    # Signal wires from UNO pins to servo left side (signal pins)
    for i, (name, title_text, y) in enumerate(servos):
        pin, color = SIGNAL[name]
        y_signal = pin_y[pin]
        # route out of UNO box to a vertical bus, then to servo
        d.line([(230, y_signal), (760, y_signal)], fill=color, width=5)
        d.line([(760, y_signal), (760, y - 20)], fill=color, width=5)
        d.line([(760, y - 20), (1030, y - 20)], fill=color, width=5)
        d.text((790, y_signal - 28), f"{pin} → {name}", font=tiny, fill=(120, 80, 0))

    # Power rails
    d.rounded_rectangle((90, 930, 1500, 980), radius=10, fill=(255, 245, 220), outline=(180, 120, 0), width=3)
    d.text((120, 936), "外部 5V 电源（建议 ≥3A）：+5V 接所有舵机红线，GND 接所有舵机棕/黑线；UNO 的 GND 也要接到这个 GND。", font=small, fill=(80, 50, 0))

    # VCC/GND bus lines
    d.line([(520, 390), (520, 260)], fill=(220, 0, 0), width=5)
    d.line([(520, 260), (1510, 260)], fill=(220, 0, 0), width=5)
    for _, _, y in servos:
        d.line([(1510, 260), (1510, y)], fill=(220, 0, 0), width=4)
        d.line([(1510, y), (1500, y)], fill=(220, 0, 0), width=4)

    d.line([(520, 785), (520, 900), (1510, 900)], fill=(80, 60, 40), width=5)
    for _, _, y in servos:
        d.line([(1510, y + 20), (1510, 900)], fill=(80, 60, 40), width=4)
        d.line([(1510, y + 20), (1500, y + 20)], fill=(80, 60, 40), width=4)
    d.line([(230, 785), (520, 785)], fill=(80, 60, 40), width=5)
    d.text((535, 275), "外部 5V +", font=small, fill=(200, 0, 0))
    d.text((535, 865), "GND / 共地", font=small, fill=(80, 60, 40))

    d.text((60, 900), "注意：不要用 UNO 的 5V 引脚同时给 4 个舵机供电；只共地，不共 5V。", font=small, fill=(200, 0, 0))

    out = Path(__file__).resolve().parent.parent / "assets" / "mearm_wiring.png"
    out.parent.mkdir(exist_ok=True)
    img.save(out)
    print(out)


if __name__ == "__main__":
    main()
