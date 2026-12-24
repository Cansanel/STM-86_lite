// ============================================================================
// Storage: SD card + FatFs + floppy/hard-disk image files
// ============================================================================
#include <string.h>
#include "ff.h"
#include "board.h"
#include "bsp_sdio.h"
#include "bsp_sdcard.h"
#include "storage.h"
#include "../mem_map.h"

extern const unsigned char g_bios_image[];
extern const unsigned int g_bios_size;

static FATFS g_fs;
static FIL   g_hd, g_fd;
static int   g_mounted, g_hd_open, g_fd_open;
static int   g_hd_rw, g_fd_rw;
static int   g_init_status;
static int   g_wp_drive[2];      // [0]=C: hard disk, [1]=A: floppy, default off

// Currently selected image per drive (8.3 name for OSD/protocol, full path for
// transparent reopen after a card/FS error). Path buffers live in the spare
// CCM tail (the RAM region has almost no static slack).
#define IMG_PATH_MAX 80
static char g_hd_name[13] = "HD.IMG";
static char g_fd_name[13] = "FD.IMG";

__attribute__((section(".ccm"), aligned(4)))
static char g_hd_path[IMG_PATH_MAX];
__attribute__((section(".ccm"), aligned(4)))
static char g_fd_path[IMG_PATH_MAX];
static int g_remounting;

static void copy_path(char *dst, const char *src)
{
    unsigned i = 0;
    if (!src)
        src = "";
    for (; src[i] && i < IMG_PATH_MAX - 1; i++)
        dst[i] = src[i];
    dst[i] = 0;
}

static void set_image_name(char *dst, const char *path)
{
    const char *base = path;
    for (const char *p = path; *p; p++)
        if (*p == '/' || *p == ':')
            base = p + 1;
    unsigned i = 0;
    for (; base[i] && i < 12; i++)
        dst[i] = base[i];
    dst[i] = 0;
}

#if FF_USE_FASTSEEK
// CLMT entries are (run length, start cluster) pairs, not one entry per
// cluster. The shipped images are contiguous (one run); 64 entries allow 31
// fragments and keep enough RAM for the enlarged audio ring.
#define FASTSEEK_DWORDS 64u
static DWORD g_hd_clmt[FASTSEEK_DWORDS];
static DWORD g_fd_clmt[FASTSEEK_DWORDS];
static int g_hd_fastseek, g_fd_fastseek;

static void fastseek_drop(FIL *f, int *active)
{
    f->cltbl = 0;
    *active = 0;
}

static void fastseek_build(FIL *f, DWORD *tbl, int *active)
{
    if (*active && f->cltbl)
        return;
    tbl[0] = FASTSEEK_DWORDS;
    f->cltbl = tbl;
    if (f_lseek(f, CREATE_LINKMAP) != FR_OK) {
        // More fragments than the table holds: fall back to normal seeking.
        f->cltbl = 0;
        *active = 0;
    } else {
        *active = 1;
    }
}
#endif

void storage_set_write_protect(int wp)
{
    g_wp_drive[0] = wp ? 1 : 0;
    g_wp_drive[1] = wp ? 1 : 0;
}

int storage_write_protected(void)
{
    return g_wp_drive[0] || g_wp_drive[1];
}

void storage_set_drive_write_protect(int drive, int wp)
{
    if (drive >= 0 && drive < 2)
        g_wp_drive[drive] = wp ? 1 : 0;
}

int storage_drive_write_protected(int drive)
{
    return (drive >= 0 && drive < 2) ? g_wp_drive[drive] : 0;
}

int storage_init(void)
{
    g_mounted = 0;
    g_hd_open = g_fd_open = 0;
    g_hd_path[0] = g_fd_path[0] = 0;
    g_remounting = 0;
#if FF_USE_FASTSEEK
    g_hd_fastseek = g_fd_fastseek = 0;
    g_hd.cltbl = 0;
    g_fd.cltbl = 0;
#endif

    int sd_ok = sd_init();
    for (int attempt = 0; sd_ok != 0 && attempt < 2; attempt++) {
        // Some cards need a longer power-up/recovery ramp after the reset
        // button interrupted a transfer.
        delay_ms(500);
        sd_ok = sd_init();
    }
    if (sd_ok != 0) {
        g_init_status = sd_card_detected() ? STORAGE_ERR_CARD
                                           : STORAGE_ERR_NO_CARD;
        return g_init_status;
    }

    FRESULT fr = f_mount(&g_fs, "", 1);
    if (fr != FR_OK) {
        g_init_status = STORAGE_ERR_CARD;
        return g_init_status;
    }
    g_mounted = 1;
    g_init_status = STORAGE_OK;
    return STORAGE_OK;
}

int storage_init_result(void)
{
    return g_init_status;
}

uint32_t storage_sd_write_kbps(void)
{
    static uint32_t cached;
    static int done;
    if (done)
        return cached;
    done = 1;
    if (!g_mounted)
        return 0;

    static const BYTE zero[512];
    static const char *const paths[2] = {
        "/STM86/SPEED.TMP", "/SPEED.TMP"
    };
    for (int p = 0; p < 2; p++) {
        FIL f;
        UINT bw = 0;
        if (f_open(&f, paths[p], FA_WRITE | FA_CREATE_ALWAYS) != FR_OK)
            continue;
        uint32_t t0 = millis();
        int ok = 1;
        for (int i = 0; i < 16; i++) {
            if (f_write(&f, zero, sizeof(zero), &bw) != FR_OK ||
                bw != sizeof(zero)) {
                ok = 0;
                break;
            }
        }
        if (ok && f_sync(&f) != FR_OK)
            ok = 0;
        uint32_t dt = millis() - t0;
        f_close(&f);
        f_unlink(paths[p]);
        if (ok) {
            if (dt == 0)
                dt = 1;
            cached = (8u * 1000u) / dt;
            if (cached == 0)
                cached = 1;
            return cached;
        }
    }
    return 0;
}

// Which SDIO init step failed (0 when the card came up), for the boot trace.
int storage_sd_error(void)
{
    return sd_last_error();
}

uint32_t storage_sd_sta(void) { return sd_last_sta(); }
uint32_t storage_sd_cmd8(void) { return sd_cmd8_resp(); }

int storage_is_mounted(void)
{
    return g_mounted;
}
uint32_t storage_card_blocks(void)
{
    uint32_t blocks = sd_block_count();
    if (blocks)
        return blocks;
    // SDIO/SPI drivers do not decode the CSD capacity; derive it from the
    // mounted volume's geometry while the card is available.
    if (g_mounted && g_fs.n_fatent > 2 && g_fs.csize)
        return (uint32_t)((uint64_t)(g_fs.n_fatent - 2u) * g_fs.csize);
    return 0;
}

static int open_image(FIL *f, const char *a, const char *b, int *rw,
                      char *path_out)
{
    FRESULT fr = f_open(f, a, FA_READ | FA_WRITE);
    if (fr == FR_OK) {
        *rw = 1;
        copy_path(path_out, a);
        return 0;
    }
    FRESULT fr_a_rw = fr;

    fr = f_open(f, b, FA_READ | FA_WRITE);
    if (fr == FR_OK) {
        *rw = 1;
        copy_path(path_out, b);
        return 0;
    }
    FRESULT fr_b_rw = fr;

    // Re-try read-only only when the write-mode attempt reached an existing
    // path (e.g. R/O attribute). FR_NO_FILE / FR_NO_PATH are deterministic
    // for the same name, so repeating those lookups cannot succeed.
    if (fr_a_rw != FR_NO_FILE && fr_a_rw != FR_NO_PATH) {
        fr = f_open(f, a, FA_READ);
        if (fr == FR_OK) {
            *rw = 0;
            copy_path(path_out, a);
            return 0;
        }
    }
    if (fr_b_rw != FR_NO_FILE && fr_b_rw != FR_NO_PATH) {
        fr = f_open(f, b, FA_READ);
        if (fr == FR_OK) {
            *rw = 0;
            copy_path(path_out, b);
            return 0;
        }
    }
    return -1;
}

int storage_open_images(int writable)
{
    (void)writable;
    if (!g_mounted)
        return -1;

    if (!g_hd_open) {
        if (open_image(&g_hd, "/STM86/IMAGES/HD.IMG", "/HD.IMG",
                       &g_hd_rw, g_hd_path) == 0)
            g_hd_open = 1;
    }
    if (!g_fd_open) {
        if (open_image(&g_fd, "/STM86/IMAGES/FD.IMG", "/FD.IMG",
                       &g_fd_rw, g_fd_path) == 0)
            g_fd_open = 1;
    }
    strcpy(g_hd_name, "HD.IMG");
    strcpy(g_fd_name, "FD.IMG");
#if FF_USE_FASTSEEK
    if (g_hd_open)
        fastseek_build(&g_hd, g_hd_clmt, &g_hd_fastseek);
    if (g_fd_open)
        fastseek_build(&g_fd, g_fd_clmt, &g_fd_fastseek);
#endif
    return (g_hd_open || g_fd_open) ? 0 : -1;
}

static int swap_image(FIL *f, int *is_open, int *rw, char *name, char *save_path,
                      DWORD *clmt, int *fast, const char *path)
{
    // Open/validate the new image BEFORE touching the current one. If the
    // card/FS fails here the guest keeps its existing disk instead of losing
    // the drive ("MOUNT FAILED" then no C:/A: until reset).
    FIL nf;
    memset(&nf, 0, sizeof(nf));
    int nrw = 1;
    FRESULT fr = f_open(&nf, path, FA_READ | FA_WRITE);
    if (fr != FR_OK) {
        fr = f_open(&nf, path, FA_READ);
        nrw = 0;
    }
    if (fr != FR_OK)
        return -1;
#if FF_USE_FASTSEEK
    nf.cltbl = 0;
#endif

    if (*is_open) {
        if (*rw && f_sync(f) != FR_OK) {
            f_close(&nf);
            return -1;
        }
        if (f_close(f) != FR_OK) {
            f_close(&nf);
            return -1;
        }
        *is_open = 0;
#if FF_USE_FASTSEEK
        fastseek_drop(f, fast);
#endif
    }

    *f = nf;
    *is_open = 1;
    *rw = nrw;
    copy_path(save_path, path);
    set_image_name(name, path);
#if FF_USE_FASTSEEK
    fastseek_build(f, clmt, fast);
#endif
    return 0;
}

int storage_swap(int drive, const char *path)
{
    if (!g_mounted || !path || !path[0])
        return -1;
    if (drive == 0) {
#if FF_USE_FASTSEEK
        return swap_image(&g_hd, &g_hd_open, &g_hd_rw, g_hd_name, g_hd_path,
                          g_hd_clmt, &g_hd_fastseek, path);
#else
        return swap_image(&g_hd, &g_hd_open, &g_hd_rw, g_hd_name, g_hd_path,
                          0, 0, path);
#endif
    }
#if FF_USE_FASTSEEK
    return swap_image(&g_fd, &g_fd_open, &g_fd_rw, g_fd_name, g_fd_path,
                      g_fd_clmt, &g_fd_fastseek, path);
#else
    return swap_image(&g_fd, &g_fd_open, &g_fd_rw, g_fd_name, g_fd_path,
                      0, 0, path);
#endif
}

const char *storage_image_name(int drive)
{
    return drive ? g_fd_name : g_hd_name;
}

static int is_img_name(const char *n)
{
    const char *dot = 0;
    for (const char *p = n; *p; p++)
        if (*p == '.')
            dot = p;
    return dot && dot[1] == 'I' && dot[2] == 'M' && dot[3] == 'G' && !dot[4];
}

static int find_img(int want, char *out)
{
    DIR d;
    FILINFO fno;
    if (f_opendir(&d, "/STM86/IMAGES") != FR_OK)
        return -1;
    int idx = 0, ok = -1;
    while (f_readdir(&d, &fno) == FR_OK && fno.fname[0]) {
        if ((fno.fattrib & AM_DIR) || !is_img_name(fno.fname))
            continue;
        if (idx == want) {
            unsigned i = 0;
            for (; fno.fname[i] && i < 12; i++)
                out[i] = fno.fname[i];
            out[i] = 0;
            ok = 0;
            break;
        }
        idx++;
    }
    f_closedir(&d);
    return ok;
}

// Directory listing for the firmware file browser: directories and *.IMG
// files, starting at real entry `start`, at most `max` entries. Returns the
// number of entries filled, or -1 when the card/directory is unavailable.
int storage_browse_list(const char *path, int start, int max,
                        char names[][13], uint8_t *isdir, int *total)
{
    if (!g_mounted || !path || !path[0])
        return -1;
    DIR d;
    FILINFO fno;
    if (f_opendir(&d, path) != FR_OK)
        return -1;

    int idx = 0, n = 0;
    while (f_readdir(&d, &fno) == FR_OK && fno.fname[0]) {
        int is_dir = (fno.fattrib & AM_DIR) != 0;
        if (!is_dir && !is_img_name(fno.fname))
            continue;
        if (idx >= start && n < max) {
            int i = 0;
            for (; fno.fname[i] && i < 12; i++)
                names[n][i] = fno.fname[i];
            names[n][i] = 0;
            if (isdir)
                isdir[n] = (uint8_t)is_dir;
            n++;
        }
        idx++;
    }
    f_closedir(&d);
    if (total)
        *total = idx;
    return n;
}

// Open the next *.IMG in /STM86/IMAGES for the given drive (0 = C:, 1 = A:).
// The currently open name defines the position, so the order of directory
// entries does not matter.
int storage_cycle_image(int drive)
{
    if (!g_mounted)
        return -1;

    const char *current = drive ? g_fd_name : g_hd_name;
    DIR d;
    FILINFO fno;
    if (f_opendir(&d, "/STM86/IMAGES") != FR_OK)
        return -1;
    int n = 0, cur = -1;
    while (f_readdir(&d, &fno) == FR_OK && fno.fname[0]) {
        if ((fno.fattrib & AM_DIR) || !is_img_name(fno.fname))
            continue;
        if (!strcmp(fno.fname, current))
            cur = n;
        n++;
    }
    f_closedir(&d);
    if (n <= 0)
        return -1;

    int want = (cur + 1) % n;
    char name[13];
    char path[40];
    if (find_img(want, name) != 0)
        return -1;
    strcpy(path, "/STM86/IMAGES/");
    strcat(path, name);
    return storage_swap(drive, path);
}

void storage_close_images(void)
{
    if (g_hd_open) {
        if (g_hd_rw) f_sync(&g_hd);
        f_close(&g_hd);
        g_hd_open = 0;
#if FF_USE_FASTSEEK
        fastseek_drop(&g_hd, &g_hd_fastseek);
#endif
    }
    if (g_fd_open) {
        if (g_fd_rw) f_sync(&g_fd);
        f_close(&g_fd);
        g_fd_open = 0;
#if FF_USE_FASTSEEK
        fastseek_drop(&g_fd, &g_fd_fastseek);
#endif
    }
}

// FatFs sets fp->err on FR_DISK_ERR and refuses all further I/O on that FIL
// until it is closed/reopened. One transient SD glitch therefore used to look
// exactly like the card being unplugged. Unmount/remount the volume, recover
// the transport if needed, and reopen the selected image paths.
static int storage_remount(void)
{
    if (g_remounting || !g_mounted)
        return -1;
    g_remounting = 1;

    g_hd_open = g_fd_open = 0;
    g_hd_rw = g_fd_rw = 0;
#if FF_USE_FASTSEEK
    g_hd.cltbl = 0;
    g_fd.cltbl = 0;
    g_hd_fastseek = g_fd_fastseek = 0;
#endif
    f_mount(0, "", 0);
    g_mounted = 0;

    if (!sd_is_ready()) {
        if (sd_init() != 0) {
            g_remounting = 0;
            return -1;
        }
    }
    if (f_mount(&g_fs, "", 1) != FR_OK) {
        g_remounting = 0;
        return -1;
    }
    g_mounted = 1;

    int ok = 0;
    if (g_hd_path[0]) {
        int rw = 0;
        if (open_image(&g_hd, g_hd_path, g_hd_path, &rw, g_hd_path) == 0) {
            g_hd_rw = rw;
            g_hd_open = 1;
            ok = 1;
#if FF_USE_FASTSEEK
            fastseek_build(&g_hd, g_hd_clmt, &g_hd_fastseek);
#endif
        }
    }
    if (g_fd_path[0]) {
        int rw = 0;
        if (open_image(&g_fd, g_fd_path, g_fd_path, &rw, g_fd_path) == 0) {
            g_fd_rw = rw;
            g_fd_open = 1;
            ok = 1;
#if FF_USE_FASTSEEK
            fastseek_build(&g_fd, g_fd_clmt, &g_fd_fastseek);
#endif
        }
    }
    g_remounting = 0;
    return ok ? 0 : -1;
}

void storage_sync(void)
{
    if (g_hd_open && g_hd_rw) {
        if (f_sync(&g_hd) != FR_OK) {
            storage_remount();
            return;
        }
    }
    if (g_fd_open && g_fd_rw) {
        if (f_sync(&g_fd) != FR_OK)
            storage_remount();
    }
}

int storage_has_fd(void)
{
    return g_fd_open;
}
int storage_has_hd(void)
{
    return g_hd_open;
}

// ---------------------------------------------------------------------------
// Emulator disk abstraction (index: 0=HD, 1=FD, 2=BIOS)
// ---------------------------------------------------------------------------
static unsigned int g_bios_pos;

int plat_disk_open(int index, const char *path, int writable)
{
    (void)path;
    if (index == 2) {
        g_bios_pos = 0;
        return 0;
    }
    if (index == 0)
        return g_hd_open ? 0 : -1;
    if (index == 1)
        return g_fd_open ? 0 : -1;
    return -1;
}

void plat_disk_close(int index)
{
    if (index == 0 && g_hd_open) {
        if (g_hd_rw) f_sync(&g_hd);
        f_close(&g_hd);
        g_hd_open = 0;
    } else if (index == 1 && g_fd_open) {
        if (g_fd_rw) f_sync(&g_fd);
        f_close(&g_fd);
        g_fd_open = 0;
    }
}

void plat_disk_close_all(void)
{
    storage_close_images();
}

int plat_disk_read(int index, unsigned char *buf, unsigned int count)
{
    if (index == 2) {
        unsigned int remain = (g_bios_pos < g_bios_size) ? (g_bios_size - g_bios_pos) : 0;
        if (count > remain) count = remain;
        if (count) {
            memcpy(buf, g_bios_image + g_bios_pos, count);
            g_bios_pos += count;
        }
        return (int)count;
    }

    FIL *f;
    if (index == 0) {
        if (!g_hd_open)
            return -1;
        f = &g_hd;
    } else if (index == 1) {
        if (!g_fd_open)
            return -1;
        f = &g_fd;
    } else {
        return -1;
    }

    FSIZE_t pos = f_tell(f);
    UINT br = 0;
    FRESULT fr = f_read(f, buf, count, &br);
    if ((fr == FR_DISK_ERR || fr == FR_INT_ERR) && storage_remount() == 0) {
        f = (index == 0) ? &g_hd : &g_fd;
        int is_open = (index == 0) ? g_hd_open : g_fd_open;
        if (is_open && f_lseek(f, pos) == FR_OK) {
            br = 0;
            fr = f_read(f, buf, count, &br);
        }
    }
    if (fr != FR_OK)
        return -1;
    return (int)br;
}

int plat_disk_write(int index, const unsigned char *buf, unsigned int count)
{
    if (index < 2 && g_wp_drive[index])
        return -1;
    FIL *f;
    if (index == 0) {
        if (!g_hd_open || !g_hd_rw)
            return -1;
        f = &g_hd;
    } else if (index == 1) {
        if (!g_fd_open || !g_fd_rw)
            return -1;
        f = &g_fd;
    } else {
        return -1;
    }

    FSIZE_t pos = f_tell(f);
    UINT bw = 0;
#if FF_USE_FASTSEEK
    FSIZE_t old_size = f_size(f);
#endif
    FRESULT fr = f_write(f, buf, count, &bw);
    if ((fr == FR_DISK_ERR || fr == FR_INT_ERR) && storage_remount() == 0) {
        f = (index == 0) ? &g_hd : &g_fd;
        int is_open = (index == 0) ? g_hd_open : g_fd_open;
        int is_rw = (index == 0) ? g_hd_rw : g_fd_rw;
        if (is_open && is_rw && f_lseek(f, pos) == FR_OK) {
            bw = 0;
            fr = f_write(f, buf, count, &bw);
        }
    }
    if (fr != FR_OK)
        return -1;
#if FF_USE_FASTSEEK
    if (f_size(f) > old_size) {
        // Extending the file may allocate new clusters; rebuild on next seek.
        if (index == 0)
            fastseek_drop(f, &g_hd_fastseek);
        else
            fastseek_drop(f, &g_fd_fastseek);
    }
#endif
    return (int)bw;
}

int plat_disk_seek(int index, unsigned int offset)
{
    if (index == 2) {
        g_bios_pos = offset;
        return (offset <= g_bios_size) ? 0 : -1;
    }
    FIL *f = (index == 0) ? &g_hd : (index == 1) ? &g_fd : 0;
    if (!f)
        return -1;
#if FF_USE_FASTSEEK
    if (index == 0)
        fastseek_build(f, g_hd_clmt, &g_hd_fastseek);
    else
        fastseek_build(f, g_fd_clmt, &g_fd_fastseek);
#endif
    FRESULT fr = f_lseek(f, offset);
    if ((fr == FR_DISK_ERR || fr == FR_INT_ERR) && storage_remount() == 0) {
        f = (index == 0) ? &g_hd : &g_fd;
        int is_open = (index == 0) ? g_hd_open : g_fd_open;
        if (is_open)
            fr = f_lseek(f, offset);
    }
    return fr == FR_OK ? 0 : -1;
}

unsigned int plat_disk_get_size(int index)
{
    if (index == 2)
        return g_bios_size;
    if (index == 0 && g_hd_open)
        return (unsigned int)f_size(&g_hd);
    if (index == 1 && g_fd_open)
        return (unsigned int)f_size(&g_fd);
    return 0;
}
