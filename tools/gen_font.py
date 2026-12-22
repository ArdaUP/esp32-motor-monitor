"""8x16 bitmap font üretici -> main/font8x16.h

Kaynak: matplotlib ile gelen DejaVu Sans Mono Bold (Bitstream Vera lisansı).
Glifler: ASCII 32..126 + Türkçe harfler + birkaç sembol. Her glif 16 bayt
(satır başına 1 bayt, bit 7 = en soldaki piksel).

Kullanım:
    tools/.venv/Scripts/python tools/gen_font.py [--preview onizleme.png]
"""
import argparse
import os

import matplotlib
import numpy as np
from PIL import Image, ImageDraw, ImageFont

W, H = 8, 16
SIZE = 13           # piksel; DejaVu Mono genişliği 0.602 em -> ~7.8 px
BASELINE = 12       # taban çizgisinin satırı (0..15)
THRESH = 110        # 0..255, antialias eşiği

EXTRA = "ÇçĞğİıÖöŞşÜü—°±■□"


def glyph_list():
    return [chr(c) for c in range(32, 127)] + list(EXTRA)


def render(ch, font):
    img = Image.new("L", (W * 3, H * 2), 0)
    d = ImageDraw.Draw(img)
    asc, _ = font.getmetrics()
    # Glifi yatayda hücreye ortala (ilerleme genişliğine göre)
    adv = font.getlength(ch)
    x0 = W + (W - adv) / 2.0
    d.text((x0, H // 2 + BASELINE - asc), ch, font=font, fill=255)
    a = np.array(img)[H // 2:H // 2 + H, W:2 * W]
    return a >= THRESH


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--preview", help="önizleme PNG yolu")
    ap.add_argument("--out", default=os.path.join(os.path.dirname(__file__), "..", "main", "font8x16.h"))
    args = ap.parse_args()

    ttf = os.path.join(os.path.dirname(matplotlib.__file__), "mpl-data", "fonts", "ttf",
                       "DejaVuSansMono-Bold.ttf")
    font = ImageFont.truetype(ttf, SIZE)
    chars = glyph_list()
    bitmaps = [render(c, font) for c in chars]

    lines = [
        "/* Otomatik üretildi: tools/gen_font.py (DejaVu Sans Mono Bold, %d px). Elle düzenlemeyin. */" % SIZE,
        "#pragma once",
        "#include <stdint.h>",
        "",
        "#define FONT_W %d" % W,
        "#define FONT_H %d" % H,
        "#define FONT_ASCII_FIRST 32",
        "#define FONT_ASCII_LAST 126",
        "#define FONT_GLYPHS %d" % len(chars),
        "",
        "/* ASCII dışı glifler: kod noktası -> indeks (FONT_ASCII_LAST - 31 + i) */",
        "static const uint16_t font_extra_cp[] = { %s };" % ", ".join("0x%04X" % ord(c) for c in EXTRA),
        "#define FONT_EXTRA_COUNT %d" % len(EXTRA),
        "",
        "static const uint8_t font8x16[FONT_GLYPHS][FONT_H] = {",
    ]
    for ch, bm in zip(chars, bitmaps):
        rows = []
        for r in range(H):
            v = 0
            for c in range(W):
                if bm[r, c]:
                    v |= 0x80 >> c
            rows.append("0x%02X" % v)
        name = ch if ch not in "\\" else "backslash"
        lines.append("    { %s }, /* U+%04X %s */" % (", ".join(rows), ord(ch), name if ch != "*" else "star"))
    lines.append("};")
    lines.append("")
    with open(args.out, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    print("yazildi:", os.path.abspath(args.out), len(chars), "glif")

    if args.preview:
        cols = 32
        rows_n = (len(chars) + cols - 1) // cols
        sc = 4
        img = np.zeros((rows_n * (H + 2), cols * (W + 2)), dtype=np.uint8)
        for i, bm in enumerate(bitmaps):
            r, c = divmod(i, cols)
            img[r * (H + 2):r * (H + 2) + H, c * (W + 2):c * (W + 2) + W] = bm * 255
        Image.fromarray(img).resize((img.shape[1] * sc, img.shape[0] * sc), Image.NEAREST).save(args.preview)
        print("onizleme:", args.preview)


if __name__ == "__main__":
    main()
