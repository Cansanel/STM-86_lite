#ifndef EMU_INT_H
#define EMU_INT_H

void emu_int_init(void);

// DOS version spoof: 0=7.10, 1=3.30, 2=5.00, 3=6.22, 4=native.
void emu_int_set_dos_version(int v);
int  emu_int_get_dos_version(void);

// INT 13h AH=16h change line (set after swapping the A: image).
void emu_int_set_floppy_change(int changed);

int emu_int10(void);
int emu_int11(void);
int emu_int15(void);
int emu_int21(void);
int emu_int2f(void);
int emu_int33(void);
int emu_int67(void);

#endif
