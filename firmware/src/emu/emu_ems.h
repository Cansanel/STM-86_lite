#ifndef EMU_EMS_H
#define EMU_EMS_H

#include <stdint.h>

#define EMS_FRAME_SEG   0xE000
#define EMS_DRIVER_SEG  0xF300
#define EMS_DRIVER_OFF  0x0012

void emu_ems_init(void);
void emu_ems_reset(void);

// E0000-EFFFF access. Returns 1 when the address belongs to the EMS frame.
int emu_ems_access(unsigned int addr, int write, unsigned char *value);

// INT 67h handler (driver vector installed by emu_int_init).
int emu_ems_int67(void);

int emu_ems_total_pages(void);
int emu_ems_free_pages(void);

#endif
