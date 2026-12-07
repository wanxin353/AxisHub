"""Bake the UI's Chinese characters as 16-pixel firmware glyphs."""
import argparse
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

parser = argparse.ArgumentParser()
parser.add_argument("font", type=Path)
parser.add_argument("source", type=Path)
args = parser.parse_args()

chars = sorted({c for path in args.source.glob("*.c")
                for c in path.read_text(encoding="utf-8-sig") if "\u3400" <= c <= "\u9fff"})
font = ImageFont.truetype(str(args.font), 16)
font.set_variation_by_axes([550])
lines = ["/* Raster subset of Noto Sans SC. See OFL-zh-font.txt. */", "#pragma once",
         "static const struct { uint16_t code; uint16_t rows[16]; } zh_font[] = {"]
for char in chars:
    img = Image.new("L", (16, 16))
    left, top, right, bottom = font.getbbox(char)
    ImageDraw.Draw(img).text(((16 - (right-left))//2-left, (16 - (bottom-top))//2-top),
                             char, font=font, fill=255)
    rows = [sum((0x8000 >> x) for x in range(16) if img.getpixel((x, y)) >= 100)
            for y in range(16)]
    assert any(rows), char
    glyph = ", ".join(f"0x{row:04x}" for row in rows)
    lines.append(f"    {{0x{ord(char):04x}, {{{glyph}}}}},")
lines.extend(["};", ""])
(args.source / "zh_font.h").write_text("\n".join(lines), encoding="utf-8")
print(f"{len(chars)} Chinese glyphs")

