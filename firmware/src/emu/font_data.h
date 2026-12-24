#ifndef FONT_DATA_H
#define FONT_DATA_H

#include <stdint.h>

// Bitmap fonts: one row per scan line, glyph pixels in bits 15..8
// (8-pixel fonts) or bits 8..0 (9-pixel fonts).
extern const uint16_t g_fnt_cga8[256][8];
extern const uint16_t g_fnt_mda9[256][14];
extern const uint16_t g_fnt_ega8[256][14];
extern const uint16_t g_fnt_vga8[256][16];
extern const uint16_t g_fnt_vga9[256][16];

typedef struct {
    const uint16_t *rows;
    uint8_t width;
    uint8_t height;
} emu_font_t;

#define EMU_FONT_CGA8 (&g_fnt_cga8[0][0])
#define EMU_FONT_MDA9 (&g_fnt_mda9[0][0])
#define EMU_FONT_EGA8 (&g_fnt_ega8[0][0])
#define EMU_FONT_VGA8 (&g_fnt_vga8[0][0])
#define EMU_FONT_VGA9 (&g_fnt_vga9[0][0])

#endif
