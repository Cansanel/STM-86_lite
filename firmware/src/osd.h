#ifndef STM86_OSD_H
#define STM86_OSD_H

// Firmware system menu drawn on the panel. PB8 (KEY1), F12 (host) or a long
// KEY_UP press opens it; the guest picture is frozen while it is open, so the
// menu never fights the renderer for the panel.
void osd_poll(void);
void osd_toggle(void);
int  osd_is_open(void);

// Composite the system menu (box + checkerboard shadow) into one panel row
// built by the guest presenter. No-op while the menu is closed.
void osd_overlay_row(int py, uint16_t *dst, int w);

// One XT scan code into the menu (0x48 up, 0x50 down, 0x4B left, 0x4D right,
// 0x1C enter, 0x01 esc). Ignored while the menu is closed.
void osd_key(unsigned char scan);

// One touch tap in panel coordinates: a row selects it; the left/right half of
// a value row changes it, an action row runs its Enter action; the title bar
// goes back and a tap outside the box closes the menu. A visible CPU/hardware
// error dialog takes the touch on its CONTINUE/RESET/MENU buttons instead.
// Ignored while the menu and fault dialog are closed.
void osd_touch(int x, int y);

// CPU fault / hardware error dialog. The guest core or the boot code reports
// the error; it is logged, the guest is paused and the panel shows the dialog
// while the SYSTEM option "SHOW CPU ERRORS" is enabled.
enum {
    OSD_FAULT_JUMP0 = 0,
    OSD_FAULT_DIV0 = 1,
    OSD_FAULT_RUNAWAY = 2,
    OSD_FAULT_NO_TF = 3,        // no TF card detected
    OSD_FAULT_TF_ERROR = 4,     // TF card init / filesystem error
    OSD_FAULT_NO_SRAM = 5       // external SRAM not detected
};
void osd_report_fault(int type, unsigned short cs, unsigned short ip);

#endif
