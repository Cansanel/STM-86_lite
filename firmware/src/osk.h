#ifndef OSK_H
#define OSK_H

#include <stdint.h>

// On-screen keyboard over the bottom half of the panel (monochrome):
//   - PB9 (KEY0) opens and closes it; a long press starts touch calibration
//   - keys push XT scan codes into the guest through emu_kbd_inject()
//   - SHIFT switches the legends to the shifted level for one character
//   - HIDE closes it and repaints the guest picture
//   - a pressed key stays inverted until 200 ms after the finger lifts
//   - opacity is 25/50/75/100 % (100 % = the original opaque keyboard)
// Touches outside the keyboard act as an absolute mouse (move + left click),
// and "TOUCH CALIBRATION" in the system menu fits the touch mapping.
void osk_init(void);
int  osk_load_cal(void);
void osk_poll(void);
void osk_toggle(void);

// Keyboard opacity in percent (only 25/50/75/100 are accepted).
void osk_set_opacity(int percent);
int  osk_get_opacity(void);
// Keyboard size: 0 = small (default, 14 px keys), 1 = large (18 px keys,
// letter top/bottom margins increased by 2 px each).
void osk_set_large(int large);
int  osk_is_large(void);
// Composite one presenter line when the keyboard is translucent. Called by
// emu_video.c after the MIPS overlay; a no-op in opaque mode.
void osk_overlay_row(int py, uint16_t *dst, int w);

int  osk_calibrating(void);
void osk_calibrate_begin(void);
void osk_calibrate_cancel(void);

#endif
