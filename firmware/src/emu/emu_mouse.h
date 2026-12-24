#ifndef EMU_MOUSE_H
#define EMU_MOUSE_H

#include <stdint.h>

void emu_mouse_reset(void);
// System-menu switches (default both ON). Master support OFF makes the mouse
// absent for guest/host and hides the cursor; touch-mouse OFF only disables
// picture-area touch -> mouse injection (OSD/OSK touch still works).
void emu_mouse_set_support(int on);
int  emu_mouse_support_enabled(void);
void emu_mouse_set_touch_enabled(int on);
int  emu_mouse_touch_enabled(void);
void emu_mouse_set_buttons(int buttons);
void emu_mouse_move_abs(int x, int y);
void emu_mouse_move_rel(int dx, int dy);
void emu_mouse_get(int *x, int *y, int *buttons);
int  emu_mouse_visible(void);
int  emu_mouse_installed(void);
void emu_mouse_int33(void);
int  emu_mouse_int15(void);

// Instruction-boundary event injection (PS/2 IRQ12 / INT 33h AX=000C).
int emu_mouse_ps2_ready(void);
int emu_mouse_take_ps2_event(unsigned short *status, unsigned short *x,
                             unsigned short *y, unsigned short *seg,
                             unsigned short *off);
int emu_mouse_cb_ready(void);
int emu_mouse_take_cb_event(unsigned short *mask, unsigned short *buttons,
                            unsigned short *x, unsigned short *y,
                            unsigned short *mx, unsigned short *my,
                            unsigned short *seg, unsigned short *off);
void emu_mouse_sync_cursor(void);
int  emu_mouse_graphics_cursor(unsigned short *screen, unsigned short *cursor,
                               int *hot_x, int *hot_y);

#endif
