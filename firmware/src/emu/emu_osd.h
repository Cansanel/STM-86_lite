#ifndef EMU_OSD_H
#define EMU_OSD_H

#include <stdint.h>

// Top-right always-on overlay (MIPS / FPS / CS:IP), not a menu and not a
// strip. Each line has its own small black box; enabled lines stack down from
// the top-right corner. All disabled by default; the SYSTEM menu or VIEW_OSD
// turns MIPS on.
int  emu_osd_row_active(int py);
void emu_osd_overlay_row(int py, uint16_t *dst, int w);
// Formats the enabled values once and reports whether a shown line changed.
// The presenter uses this to repaint only the overlay band when needed.
int  emu_osd_repaint_needed(void);
void emu_osd_set_enable(int on);          // MIPS line
int  emu_osd_enabled(void);
void emu_osd_set_fps_enable(int on);      // FPS line
int  emu_osd_fps_enabled(void);
void emu_osd_set_csip_enable(int on);     // CS:IP line
int  emu_osd_csip_enabled(void);
void emu_osd_note(const char *msg);   // kept for callers; no strip to show it

#endif
