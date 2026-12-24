#ifndef STORAGE_H
#define STORAGE_H

#include <stdint.h>

// storage_init() result codes.
enum {
    STORAGE_OK = 0,
    STORAGE_ERR_NO_CARD = -1,   // no TF card answered on the socket
    STORAGE_ERR_CARD = -2       // card answered, but init or mount failed
};

int  storage_init(void);
int  storage_init_result(void); // last storage_init() result code
int  storage_sd_error(void);   // SDIO init failure step (0 = card is up)
uint32_t storage_sd_sta(void); // SDIO status at the failure
uint32_t storage_sd_cmd8(void);
int  storage_is_mounted(void);
uint32_t storage_card_blocks(void);
int  storage_open_images(int writable);
void storage_close_images(void);
void storage_sync(void);
int  storage_has_fd(void);
int  storage_has_hd(void);

// Runtime disk services: 0 = C: hard disk, 1 = A: floppy.
void storage_set_write_protect(int wp);
int  storage_write_protected(void);
void storage_set_drive_write_protect(int drive, int wp);
int  storage_drive_write_protected(int drive);
int  storage_swap(int drive, const char *path);

// Firmware OSD image switcher: advance to the next *.IMG in
// /STM86/IMAGES and report the currently selected 8.3 name.
int  storage_cycle_image(int drive);      // drive 0 = C:, 1 = A:
const char *storage_image_name(int drive);

// Firmware file browser: list directories and *.IMG files of `path` starting
// at real entry `start`. Fills up to `max` 8.3 names and directory flags.
// Returns the number of entries filled (-1 when the card is unavailable).
int  storage_browse_list(const char *path, int start, int max,
                         char names[][13], uint8_t *isdir, int *total);

// One-shot scratch-file write benchmark for the OSD INFO page (KB/s, 0 = N/A).
uint32_t storage_sd_write_kbps(void);

#endif
