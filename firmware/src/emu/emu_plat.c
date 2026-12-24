// ============================================================================
// Emulator platform glue: BIOS load, console, keyboard, RTC, status
// ============================================================================
#include <string.h>
#include <time.h>
#include "board.h"
#include "emu/stm86.h"
#include "emu/emu.h"
#include "emu/emu_mouse.h"
#include "emu/emu_video.h"
#include "emu/emu_sound.h"
#include "emu/emu_int.h"
#include "emu/emu_ems.h"
#include "bsp/storage.h"
#include "proto/proto.h"
#include "../osd.h"

extern const unsigned char g_bios_image[];
extern const unsigned int g_bios_size;
extern volatile uint32_t g_cpu_insn_count;

#define HID_KBD_QUEUE 64
static uint8_t hid_ascii[HID_KBD_QUEUE];
static uint8_t hid_scan[HID_KBD_QUEUE];
static uint8_t hid_head, hid_tail;

static int g_paused;
static int g_running;
static uint32_t g_start_ms;
static int g_boot_order;    // 0 = A:, 1 = C:
static volatile uint8_t g_osd_hotkey;   // F12 seen, not yet consumed by the OSD

// ---------------------------------------------------------------------------
// Console / keyboard
// ---------------------------------------------------------------------------
void plat_putchar(char ch)
{
    // 8086tiny's BIOS prints through this hook instead of writing B800, so
    // mirror the console into the text page for the LCD / GET_TEXT. In
    // graphics modes B8000 is used as EGA/VGA plane storage; skip the mirror.
    if (emu_video_is_text())
        emu_term_putchar((unsigned char)ch);
    proto_console_putc(ch);
}

void emu_kbd_inject(unsigned char ascii, unsigned char scan)
{
    // F12 belongs to the firmware menu, never to the guest. Keeping it out of
    // the HID queue means the hotkey still works when the guest has stopped
    // draining keys (crashed program, CLI loop): otherwise a stranded make or
    // break code at the head of the queue blocked the menu forever.
    if ((scan & 0x7F) == 0x58) {
        if (!(scan & 0x80))
            g_osd_hotkey = 1;
        return;
    }

    // While the menu is open its navigation keys belong to the menu, not to
    // the guest: otherwise arrows/Enter would also move the guest's cursor or
    // pick a menu entry in the program running behind the panel.
    if (osd_is_open()) {
        switch (scan & 0x7F) {
        case 0x01: case 0x1C: case 0x48: case 0x50: case 0x4B: case 0x4D:
            if (!(scan & 0x80))
                osd_key((unsigned char)(scan & 0x7F));
            return;
        default:
            break;
        }
    }

    uint8_t next = (uint8_t)((hid_head + 1) & (HID_KBD_QUEUE - 1));
    if (next == hid_tail)
        return;
    hid_ascii[hid_head] = ascii;
    hid_scan[hid_head] = scan;
    hid_head = next;
}

int plat_osd_hotkey_take(void)
{
    int v = g_osd_hotkey;
    g_osd_hotkey = 0;
    return v;
}

int plat_kbd_pop(unsigned char *ascii, unsigned char *scan)
{
    if (hid_head != hid_tail) {
        *ascii = hid_ascii[hid_tail];
        *scan = hid_scan[hid_tail];
        hid_tail = (uint8_t)((hid_tail + 1) & (HID_KBD_QUEUE - 1));
        return 1;
    }
    // The lite board has no keyboard matrix: all guest input arrives through
    // the UART protocol (KEY / TEXT frames).
    return 0;
}

// Non-destructive variant used by the status code.
int plat_kbd_peek(unsigned char *ascii, unsigned char *scan)
{
    if (hid_head != hid_tail) {
        *ascii = hid_ascii[hid_tail];
        *scan = hid_scan[hid_tail];
        return 1;
    }
    return 0;
}

void plat_get_rtc(struct tm *buf)
{
    int year, mon, day, hour, min, sec;
    board_uptime_clock(&year, &mon, &day, &hour, &min, &sec);
    memset(buf, 0, sizeof(*buf));
    buf->tm_year = year - 1900;
    buf->tm_mon = mon - 1;
    buf->tm_mday = day;
    buf->tm_hour = hour;
    buf->tm_min = min;
    buf->tm_sec = sec;
}

void plat_wait_key(void)
{
}

void emu_io_inject(unsigned int port, unsigned char value)
{
    io_write8(port, value);
}

unsigned char emu_io_peek(unsigned int port)
{
    return io_read8(port);
}

// ---------------------------------------------------------------------------
// BIOS / CPU
// ---------------------------------------------------------------------------
static int load_bios(void)
{
    uint8_t chunk[512];
    uint32_t total = 0;

    if (plat_disk_open(2, "bios", 0) != 0)
        return -1;

    // Stop before page 31 (F8000); the BIOS image only covers F0100-F1EF1.
    while (total < 0x7F00) {
        uint32_t want = 0x7F00 - total;
        if (want > sizeof(chunk)) want = sizeof(chunk);
        int n = plat_disk_read(2, chunk, want);
        if (n <= 0) break;
        mem_block_write(REGS_BASE + 0x100 + total, chunk, (uint32_t)n);
        total += (uint32_t)n;
    }
    if (!total)
        return -1;

    // The 8086tiny BIOS sets its POST stack to F000:F000 (linear 0xFF000).
    // Page 31 is ordinary writable internal RAM now, so no patch is needed;
    // the original "MOV SP,0xF000" runs unmodified.
    return 0;
}

static void load_bios_tables(void)
{
    for (int i = 0; i < 20; i++) {
        unsigned short off = mem_read16(REGS_BASE + 2 * (0x81 + i));
        for (int j = 0; j < 256; j++)
            bios_table_lookup[i][j] = mem_read8(REGS_BASE + off + j);
    }

    // Pack the six per-instruction decode fields into two CCM tables so the
    // interpreter does 2 loads instead of 6 byte-table lookups per instruction.
    for (int op = 0; op < 256; op++) {
        unsigned int mod_size = bios_table_lookup[TABLE_I_MOD_SIZE][op];
        // Register-operand class, precomputed so the interpreter tests one
        // bit instead of four opcode-range compares per ModR/M instruction.
        uint32_t cls = 0;
        if (mod_size) {
            if (op >= 0x88 && op <= 0x8B)
                cls = OPF_REG_MOV;
            else if (op <= 0x3D && (op & 7) <= 5)
                cls = OPF_REG_ALU;
        }
        g_op_info[op] = cls |
            (uint32_t)bios_table_lookup[TABLE_XLAT_OPCODE][op] |
            ((uint32_t)bios_table_lookup[TABLE_XLAT_SUBFUNCTION][op] << 8) |
            ((uint32_t)mod_size << 16) |
            ((uint32_t)bios_table_lookup[TABLE_STD_FLAGS][op] << 24);
        g_op_len[op] =
            (uint16_t)bios_table_lookup[TABLE_BASE_INST_SIZE][op] |
            ((uint16_t)bios_table_lookup[TABLE_I_W_SIZE][op] << 8);
    }

    // Fold the ModR/M address tables (rows 0-3 for mod != 0, rows 4-7 for
    // mod == 0) and the four conditional-jump flag tables into packed
    // descriptors so the interpreter uses one load per decode step.
    for (int m = 0; m < 2; m++) {
        int base = m * 4;
        for (int rm = 0; rm < 8; rm++) {
            g_rm_info[m][rm] =
                (uint32_t)bios_table_lookup[base + 0][rm] |
                ((uint32_t)bios_table_lookup[base + 1][rm] << 8) |
                ((uint32_t)bios_table_lookup[base + 2][rm] << 16) |
                ((uint32_t)bios_table_lookup[base + 3][rm] << 24);
        }
    }
    for (int c = 0; c < 8; c++) {
        g_cond_info[c] =
            (uint32_t)bios_table_lookup[TABLE_COND_JUMP_DECODE_A][c] |
            ((uint32_t)bios_table_lookup[TABLE_COND_JUMP_DECODE_B][c] << 8) |
            ((uint32_t)bios_table_lookup[TABLE_COND_JUMP_DECODE_C][c] << 16) |
            ((uint32_t)bios_table_lookup[TABLE_COND_JUMP_DECODE_D][c] << 24);
    }
    // Hot parity lookup in CCM (the 5 KB BIOS table stays in SRAM and is
    // only touched at boot after this point).
    for (int i = 0; i < 256; i++)
        g_parity[i] = bios_table_lookup[TABLE_PARITY_FLAG][i];
}

static void emu_devices_init(void)
{
    emu_int_init();
    emu_video_init();
    emu_sound_reset();
    emu_ems_init();
}

static void emu_disk_boot_setup(void)
{
    int hd_ok = plat_disk_open(0, "hd.img", 1);
    int fd_ok = plat_disk_open(1, "fd.img", 1);
    int boot_hd;
    if (g_boot_order == 1)
        boot_hd = (hd_ok == 0) || (fd_ok != 0);
    else
        boot_hd = (fd_ok != 0) && (hd_ok == 0);
    regs8[REG_DL] = boot_hd ? 0x80 : 0x00;

    unsigned int hd_size = plat_disk_get_size(0);
    if (hd_size) {
        regs16[REG_AX] = (unsigned short)(hd_size >> 9);
        regs16[REG_CX] = (unsigned short)(hd_size >> 25);
    }
}

static void mips_window_reset(void);

// Report one parallel port at 0x378 in the BIOS data area so DOS games can
// find the Covox. The 8086tiny BIOS itself never fills these fields.
static void bda_lpt_init(void)
{
    mem_write16(0x408, 0x0378);
    mem_write16(0x40A, 0);
    mem_write16(0x40C, 0);
    mem_write16(0x40E, 0);
    uint16_t eq = mem_read16(0x410);
    mem_write16(0x410, (uint16_t)((eq & 0x3FFF) | 0x4000));
}

void emu_init(void)
{
    mem_init();
    cpu_init();

    if (load_bios() == 0) {
        load_bios_tables();
        g_running = 1;
    }
    emu_devices_init();

    emu_disk_boot_setup();
    bda_lpt_init();
    reg_ip = 0x100;

    g_start_ms = millis();
    g_paused = 0;
    mips_window_reset();
}

void emu_reset(void)
{
    mem_init();
    cpu_init();
    if (load_bios() == 0)
        load_bios_tables();
    emu_devices_init();
    emu_disk_boot_setup();
    bda_lpt_init();
    reg_ip = 0x100;
    g_paused = 0;
    g_running = 1;
    mips_window_reset();
}

void emu_run_slice(uint32_t instructions)
{
    if (!g_running || g_paused)
        return;
    cpu_run_slice(instructions);

    // The BIOS POST overwrites the equipment word after emu_init(); (re)apply
    // the LPT fields as soon as the guest reaches the boot sector, before DOS
    // or a game can look for a parallel port.
    uint16_t cs = regs16[REG_CS];
    uint16_t ip = reg_ip;
    if ((cs == 0 && ip >= 0x7C00 && ip < 0x7E00) ||
        (cs == 0x07C0 && ip < 0x0200)) {
        if (mem_read16(0x408) != 0x0378 ||
            (mem_read16(0x410) & 0xC000) != 0x4000)
            bda_lpt_init();
    }
}

void emu_set_paused(int paused) { g_paused = paused; }
int  emu_is_paused(void) { return g_paused; }
int  emu_is_running(void) { return g_running; }

uint32_t emu_mips(void)
{
    uint32_t elapsed = millis() - g_start_ms;
    if (!elapsed)
        return 0;
    return (uint32_t)((uint64_t)g_cpu_insn_count * 1000u / elapsed);
}

// Sliding-window 8086 throughput for the GUI speed readout. The value is
// refreshed at most every 500 ms (the frontend polls status once a second),
// so it tracks the current workload instead of the boot-time average.
static uint32_t s_mips_insn;
static uint32_t s_mips_ms;
static uint32_t s_mips_x100;

static void mips_window_reset(void)
{
    s_mips_insn = g_cpu_insn_count;
    s_mips_ms = millis();
    s_mips_x100 = 0;
}

uint32_t emu_mips_x100(void)
{
    uint32_t now = millis();
    uint32_t elapsed = now - s_mips_ms;
    if (elapsed >= 500) {
        uint32_t d = g_cpu_insn_count - s_mips_insn;
        // 0.01 MIPS == instructions per 100 us
        s_mips_x100 = (uint32_t)((uint64_t)d * 100u /
                                 ((uint64_t)elapsed * 1000u));
        s_mips_insn = g_cpu_insn_count;
        s_mips_ms = now;
    }
    return s_mips_x100;
}

void emu_load_mem(uint32_t addr, const uint8_t *data, uint32_t len)
{
    mem_block_write(addr, data, len);
}

void emu_set_cs_ip(uint16_t cs, uint16_t ip)
{
    seg_set(REG_CS, cs);
    reg_ip = ip;
}

void emu_set_boot_order(int order)
{
    g_boot_order = order ? 1 : 0;
}

int emu_boot_order(void)
{
    return g_boot_order;
}

void emu_set_write_protect(int wp)
{
    storage_set_write_protect(wp);
}

int emu_write_protected(void)
{
    return storage_write_protected();
}

int emu_swap_disk(int drive, const char *path)
{
    if (storage_swap(drive ? 1 : 0, path) != 0)
        return -1;
    if (drive)
        emu_int_set_floppy_change(1);
    return 0;
}

void emu_get_status(emu_status_t *st)
{
    // The ADC conversion busy-waits for EOC; in simulation it never arrives.
    // battery_millivolts_cached() shares one 5 s sample with the OSD.
    memset(st, 0, sizeof(*st));
    st->fw_version = 0x00010000u;
    st->uptime_ms = millis() - g_start_ms;
    st->mips_x10 = emu_mips() / 100000u;
    st->mips_x100 = emu_mips_x100();
    st->cs = regs16[REG_CS];
    st->ip = reg_ip;
    st->ax = regs16[REG_AX];
    st->bx = regs16[REG_BX];
    st->cx = regs16[REG_CX];
    st->dx = regs16[REG_DX];
    st->video_mode = mem_read8(0x449);
    st->video_graphics = (uint8_t)emu_video_graphics_flag();
    st->running = (uint8_t)g_running;
    st->paused = (uint8_t)g_paused;
    {
        int mx, my, mb;
        emu_mouse_get(&mx, &my, &mb);
        st->mouse_x = (int16_t)mx;
        st->mouse_y = (int16_t)my;
        st->mouse_buttons = (uint8_t)mb;
    }
    st->card_present = (uint8_t)storage_is_mounted();
    st->card_blocks = storage_card_blocks();
    st->battery_mv = 0;         // no battery monitor on this board
}
