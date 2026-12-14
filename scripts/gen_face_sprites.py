"""Slice the 2x4 3D toddler expression sheet into 8 centered 240x240 baseline JPEGs
and emit c:/Robo/src/robot_main/face_sprites.h (PROGMEM arrays for LovyanGFX TJpgDec).
"""
import io
from pathlib import Path
from PIL import Image

SRC = Path(r"C:\Users\DELL\.gemini\antigravity\brain\7855c10e-d917-46fa-b33e-a3a6cae23a27\toddler_expressions_2x4_1797277820210.jpg")
OUT_H = Path(r"c:\Robo\src\robot_main\face_sprites.h")
NAMES = [
    ("IDLE",      0, 0),
    ("BLINK",     0, 1),
    ("LISTENING", 0, 2),
    ("THINKING",  0, 3),
    ("HAPPY",     1, 0),
    ("SPEAKING",  1, 1),
    ("SURPRISED", 1, 2),
    ("SAD",       1, 3),
]

img = Image.open(SRC).convert("RGB")
W, H = img.size
cell_w = W / 4.0
cell_h = H / 2.0
print(f"Source sheet: {W}x{H} -> cell {cell_w:.1f}x{cell_h:.1f}")

lines = [
    "#pragma once",
    "#include <Arduino.h>",
    "#include <pgmspace.h>",
    "",
    "// 8 pre-rendered 240x240 baseline JPEGs (3D Pixar-style Indian toddler expressions)",
    "// Decoded once into PSRAM at boot for tear-free 30 FPS blinking and lip-sync.",
    "enum FaceFrameId : uint8_t {",
    "    FACE_IDLE = 0,",
    "    FACE_BLINK,",
    "    FACE_LISTENING,",
    "    FACE_THINKING,",
    "    FACE_HAPPY,",
    "    FACE_SPEAKING,",
    "    FACE_SURPRISED,",
    "    FACE_SAD,",
    "    FACE_FRAME_COUNT",
    "};",
    "",
]

total_bytes = 0
for name, row, col in NAMES:
    x0 = int(round(col * cell_w))
    y0 = int(round(row * cell_h))
    x1 = int(round((col + 1) * cell_w))
    y1 = int(round((row + 1) * cell_h))
    tile = img.crop((x0, y0, x1, y1))

    # Center-crop to exact square (1:1) using the smaller dimension so head stays centered
    tw, th = tile.size
    side = min(tw, th)
    cx, cy = tw // 2, th // 2
    sq = tile.crop((cx - side // 2, cy - side // 2, cx - side // 2 + side, cy - side // 2 + side))
    sq = sq.resize((240, 240), Image.Resampling.LANCZOS)

    # Crush near-black pixels (<= 8) to pure #000000 so IPS backlight shows zero grey box
    px = sq.load()
    for yy in range(240):
        for xx in range(240):
            r, g, b = px[xx, yy]
            if r <= 8 and g <= 8 and b <= 8:
                px[xx, yy] = (0, 0, 0)

    buf = io.BytesIO()
    # CRITICAL: progressive=False (LovyanGFX TJpgDec requires baseline JPEG)
    sq.save(buf, format="JPEG", quality=86, optimize=True, progressive=False, subsampling=0)
    data = buf.getvalue()
    total_bytes += len(data)
    print(f"  {name:10s}: {len(data):6d} bytes")

    lines.append(f"static const uint8_t kFace{name.title()}Jpg[] PROGMEM = {{")
    for i in range(0, len(data), 16):
        chunk = ", ".join(f"0x{b:02x}" for b in data[i:i + 16])
        comma = "," if (i + 16) < len(data) else ""
        lines.append(f"    {chunk}{comma}")
    lines.append("};")
    lines.append("")

lines.append("static const uint8_t* const kFaceJpgData[FACE_FRAME_COUNT] = {")
lines.append("    " + ", ".join(f"kFace{n.title()}Jpg" for n, _, _ in NAMES))
lines.append("};")
lines.append("static const size_t kFaceJpgLen[FACE_FRAME_COUNT] = {")
lines.append("    " + ", ".join(f"sizeof(kFace{n.title()}Jpg)" for n, _, _ in NAMES))
lines.append("};")

OUT_H.write_text("\n".join(lines) + "\n", encoding="utf-8")
print(f"WROTE {OUT_H} ({total_bytes} JPEG bytes total across {len(NAMES)} frames)")
