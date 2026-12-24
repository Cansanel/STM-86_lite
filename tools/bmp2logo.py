#!/usr/bin/env python3
# Convert logo.bmp (1-bit) into firmware/src/boot_logo.c/h.
# The boot UI expands the bitmap row by row, so 2 KB of flash is enough.
import os
import sys
from PIL import Image

here = os.path.dirname(os.path.abspath(__file__))
root = os.path.dirname(here)
src = os.path.join(root, "logo.bmp")
out_c = os.path.join(root, "firmware", "src", "boot_logo.c")
out_h = os.path.join(root, "firmware", "src", "boot_logo.h")

im = Image.open(src).convert("1")
w, h = im.size
px = im.load()
white = sum(1 for y in range(h) for x in range(w) if px[x, y])
print("size %dx%d, %d lit pixels" % (w, h, white))

rows = []
for y in range(h):
    bits = bytearray((w + 7) // 8)
    for x in range(w):
        if px[x, y]:
            bits[x >> 3] |= 0x80 >> (x & 7)
    rows.append(bits)

with open(out_c, "w", encoding="utf-8", newline="\n") as f:
    f.write("// Generated from logo.bmp by tools/bmp2logo.py - do not edit.\n")
    f.write("// 1 bpp, MSB first, rows top to bottom; expanded by boot_logo_draw().\n")
    f.write('#include <stdint.h>\n#include "boot_logo.h"\n\n')
    f.write("const uint16_t g_boot_logo_w = %du;\n" % w)
    f.write("const uint16_t g_boot_logo_h = %du;\n\n" % h)
    f.write("const uint8_t g_boot_logo_bits[] = {\n")
    for y, r in enumerate(rows):
        f.write("    " + ",".join("0x%02X" % b for b in r) + ",  // %d\n" % y)
    f.write("};\n")

with open(out_h, "w", encoding="utf-8", newline="\n") as f:
    f.write("#ifndef BOOT_LOGO_H\n#define BOOT_LOGO_H\n\n#include <stdint.h>\n\n")
    f.write("extern const uint16_t g_boot_logo_w;\nextern const uint16_t g_boot_logo_h;\n")
    f.write("extern const uint8_t g_boot_logo_bits[];\n\n#endif\n")

print("wrote", out_c)
