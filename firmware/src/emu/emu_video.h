#ifndef EMU_VIDEO_H
#define EMU_VIDEO_H

#include <stdint.h>

// Adapter selection (auto/MDA/HGC/CGA/EGA/VGA/MCGA).
enum {
    EMU_ADAPTER_AUTO = 0,
    EMU_ADAPTER_MDA,
    EMU_ADAPTER_HGC,
    EMU_ADAPTER_CGA,
    EMU_ADAPTER_EGA,
    EMU_ADAPTER_VGA,
    EMU_ADAPTER_MCGA
};

// Lite zoom settings. The panel is 320x240 while the adapters emit 320x200 ..
// 720x400, so "fit" shrinks the whole picture to fit (letterboxed, centred)
// and the other modes sample 1:1 / 1:2 / 1:4 with a pannable viewport. The
// optional MIPS indicator is a top-right overlay, not a separate strip.
enum {
    EMU_SCALE_FIT = 0,
    EMU_SCALE_1X,
    EMU_SCALE_HALF,
    EMU_SCALE_QUARTER,
    EMU_SCALE_FILL          // stretch to the panel, ignore aspect ratio
};

void emu_video_init(void);
void emu_video_reset(void);
void emu_video_restore(void);
void emu_video_tick(void);

void emu_video_set_adapter(int adapter);
int  emu_video_adapter(void);
void emu_video_set_mode(int mode);

// I/O ports (3B0-3DF).
unsigned char emu_video_io_read(unsigned int port, unsigned char raw);
void emu_video_io_write(unsigned int port, unsigned char value);

// INT 10h subset. Returns 1 when the function was handled.
int  emu_video_int10(void);

// Planar VRAM access hooks used by stm86_mem.c. Return 1 when handled.
int  emu_video_read8(unsigned int addr, unsigned char *out);
int  emu_video_read16(unsigned int addr, unsigned short *out);
int  emu_video_write8(unsigned int addr, unsigned char value);
int  emu_video_write16(unsigned int addr, unsigned short value);

extern volatile int g_video_row_mode;
extern uint32_t g_video_write_bytes;
void emu_video_note_write(unsigned int addr);
void emu_video_note_write_range(unsigned int addr, unsigned int len);

// Bulk REP STOS / REP MOVS into planar A0000 (all write modes). MOVS source
// is a linear pointer; the CPU side splits at 32 KB backing pages.
int  emu_video_rep_stos(unsigned int addr, unsigned char lo, unsigned char hi,
                        unsigned int count, unsigned int step);
int  emu_video_rep_movs(unsigned int dst_addr, const unsigned char *src,
                        unsigned int count, unsigned int step);

// Guest-visible geometry for INT 33h / status.
int  emu_video_is_text(void);
int  emu_video_is_graphics(void);
int  emu_video_is_planar_color(void);
void emu_video_geometry(int *cols, int *rows, int *cell_w, int *cell_h,
                        int *src_w, int *src_h);
int  emu_video_graphics_flag(void);

// Zoom / viewport control (firmware keys, OSD strip and the UART protocol).
void emu_video_set_scale(int mode);
int  emu_video_scale_mode(void);
int  emu_video_div(void);
void emu_video_pan(int dx, int dy);
void emu_video_set_view(int x, int y);
void emu_video_view(int *x, int *y);
void emu_video_source_size(int *w, int *h);
// Actual size of the scaled picture in panel pixels (FIT may be fractional).
void emu_video_output_size(int *w, int *h);
void emu_video_force_full(void);
// Force the next presented frame to rebuild only panel rows [y0, y1]
// inclusive (used by the live OSD overlay).
void emu_video_force_rows(int y0, int y1);
// Hold the panel (e.g. while the LCD self-test is displayed); releasing it
// forces a full repaint.
void emu_video_set_hold(int on);
// Limit presentation to panel rows [0, y). Rows below stay untouched, so an
// overlay (on-screen keyboard) can own the bottom of the panel while the guest
// picture keeps running above it. LCD_PANEL_H restores the full panel.
void emu_video_set_bottom_limit(int y);
// Map a panel coordinate through the current zoom/viewport to guest pixels.
void emu_video_panel_to_source(int px, int py, int *sx, int *sy);

// Presentation counters for the status frame / info strip.
uint32_t emu_video_frames(void);
uint32_t emu_video_fps(void);

// Panel refresh cap (5/10/24/30/48/60 fps; default 30).
int  emu_video_refresh_rate(void);
void emu_video_set_refresh_rate(int fps);

// Renderer hook for the software mouse cursor.
void emu_video_mouse_moved(void);
void emu_video_mouse_state(int visible, int x, int y, int buttons);

// F000:D000/E000/F000 ROM fonts + INT 1F/43 vectors.
void emu_video_install_bios_fonts(void);

#endif
