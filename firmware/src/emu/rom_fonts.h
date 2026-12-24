#ifndef ROM_FONTS_H
#define ROM_FONTS_H

#include <stdint.h>

// BIOS font blocks (F000:FD00 / FE00 / FF00). They are copied into the
// writable internal page 31 during mem_init(); Flash only holds the template.
extern const uint8_t g_rom_font_ega[4096];
extern const uint8_t g_rom_font_vga[4096];
extern const uint8_t g_rom_font_cga[4096];

// F000:FC10 mouse host-call stub (0F 05; IRET), copied to page 31 offset
// 0x4010. The former XMS stub at F000:C000 is gone with the XMS emulation.
extern const uint8_t g_rom_stub_page[0x13];

#endif
