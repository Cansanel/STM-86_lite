#ifndef BSP_TOUCH_H
#define BSP_TOUCH_H

#include <stdint.h>

// XPT2046 4-wire touch controller on the TFT FPC (J6 pins 22-27).
void touch_init(void);

// 1 while the panel is touched, with the position in panel coordinates
// (0..319, 0..239, matching lcd_fill_rect). Returns 0 when released or when
// the sample is not a plausible touch.
int touch_read(int *x, int *y);

// Same, but returns the raw 12-bit ADC pair (for calibration and logging).
int touch_read_raw(uint16_t *x, uint16_t *y);

// Boot-time diagnostic: one untimed X/Y pair plus the T_PEN level.
void touch_diag(uint16_t *x, uint16_t *y, int *pen);

// Last raw 12-bit ADC pair, for calibration logging.
void touch_last_raw(uint16_t *x, uint16_t *y);

// Touch calibration: five raw samples at known panel points, fitted to an
// affine transform (handles swapped/mirrored axes as well as offset/scale).
// The result is stored on the SD card and reloaded by touch_cal_load().
void touch_cal_load(void);
void touch_cal_begin(void);
void touch_cal_point(int index, int tx, int ty, uint16_t rx, uint16_t ry);
int  touch_cal_finish(void);        // 1 = applied, 0 = rejected
int  touch_cal_valid(void);         // 1 when a calibration is in use

#endif
