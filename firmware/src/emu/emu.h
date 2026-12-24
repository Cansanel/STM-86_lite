#ifndef EMU_H
#define EMU_H

#include <stdint.h>

typedef struct {
    uint32_t fw_version;
    uint32_t uptime_ms;
    uint32_t mips_x10;      // cumulative average since start, 0.1 MIPS units
    uint32_t mips_x100;     // ~1 s sliding window, 0.01 MIPS units
    uint16_t cs, ip;
    uint16_t ax, bx, cx, dx;
    uint8_t  video_mode;
    uint8_t  video_graphics;
    uint8_t  running;
    uint8_t  paused;
    int16_t  mouse_x, mouse_y;
    uint8_t  mouse_buttons;
    uint8_t  card_present;
    uint32_t card_blocks;
    int32_t  battery_mv;
} emu_status_t;

void emu_init(void);
void emu_reset(void);
void emu_run_slice(uint32_t instructions);
uint32_t emu_mips(void);
uint32_t emu_mips_x100(void);
void emu_set_paused(int paused);
int  emu_is_paused(void);
int  emu_is_running(void);
void emu_get_status(emu_status_t *st);
void emu_load_mem(uint32_t addr, const uint8_t *data, uint32_t len);
void emu_set_cs_ip(uint16_t cs, uint16_t ip);
void emu_io_inject(unsigned int port, unsigned char value);
unsigned char emu_io_peek(unsigned int port);

// Disk/system services.
void emu_set_boot_order(int order);      // 0 = A:, 1 = C:
int  emu_boot_order(void);
void emu_set_write_protect(int wp);
int  emu_write_protected(void);
int  emu_swap_disk(int drive, const char *path); // 0 = C:, 1 = A:

// BIOS console (INT 10h / emulator putchar) mirror into the text page.
void emu_term_putchar(unsigned char c);
void emu_term_reset(void);

#endif
