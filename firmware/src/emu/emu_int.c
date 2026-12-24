// ============================================================================
// BIOS patches and interrupt hooks
// ----------------------------------------------------------------------------
// Keeps the 8086tiny BIOS image untouched on disk. Installs the mouse/EMS/PS2
// stubs; the XMS driver and its F000:C000 stub were removed with HMA.
// ============================================================================
#include <string.h>
#include "stm86.h"
#include "emu_int.h"
#include "emu_video.h"
#include "emu_sound.h"
#include "emu_mouse.h"
#include "emu_ems.h"

static uint8_t g_dos_major = 7, g_dos_minor = 10;
static int g_dos_spoof = 1;
static int g_dos_ver_cfg;        // 0 = 7.10, 1 = 3.30, 2 = 5.00, 3 = 6.22, 4 = native
static int g_floppy_change_off = -1;

// BIOS PS/2 interrupt stub.
static const uint8_t ps2_bios_stub[] = {
    0x50, 0x53, 0x1E,
    0xB8, 0x00, 0xF0,
    0x8E, 0xD8,
    0xA1, 0x40, 0x2F,
    0x0B, 0x06, 0x42, 0x2F,
    0x74, 0x1A,
    0xA0, 0x44, 0x2F,
    0x30, 0xE4,
    0x50,
    0xA0, 0x45, 0x2F,
    0x30, 0xE4,
    0x50,
    0xA0, 0x46, 0x2F,
    0x30, 0xE4,
    0x50,
    0x50,
    0xFF, 0x1E, 0x40, 0x2F,
    0x83, 0xC4, 0x08,
    0x1F, 0x5B, 0x58,
    0xCF
};

void emu_int_set_dos_version(int v)
{
    g_dos_ver_cfg = v;
    g_dos_spoof = (v != 4);
    switch (v) {
    case 1: g_dos_major = 3; g_dos_minor = 30; break;
    case 2: g_dos_major = 5; g_dos_minor = 0; break;
    case 3: g_dos_major = 6; g_dos_minor = 22; break;
    default: g_dos_major = 7; g_dos_minor = 10; break;
    }
}

int emu_int_get_dos_version(void)
{
    return g_dos_ver_cfg;
}

static void patch_bda_rows(void)
{
    static const uint8_t pat[8] = { 0x1E, 0x00, 0x3E, 0x00, 0x19, 0x00, 0x00, 0x00 };
    for (uint32_t i = 0xF0000u + 0x100u; i + 8 < 0xFFFFFu; i++) {
        int ok = 1;
        for (int j = 0; j < 8; j++) {
            if (mem_read8(i + (uint32_t)j) != pat[j]) {
                ok = 0;
                break;
            }
        }
        if (ok) {
            mem_write8(i + 4, 24);   // 25 rows
            break;
        }
    }
}

void emu_int_set_floppy_change(int changed)
{
    if (g_floppy_change_off < 0)
        return;
    mem_write8(0xF0000u + 0x100u + (uint32_t)g_floppy_change_off,
               changed ? 0x06 : 0x00);
}

// Locate the INT 13h AH=16h "mov ah,0" immediate in the BIOS copy.
static void find_floppy_change(void)
{
    g_floppy_change_off = -1;
    for (uint32_t i = 0xF0000u + 0x100u; i + 17 < 0xFFFFFu; i++) {
        if (mem_read8(i + 0) == 0xB4 && mem_read8(i + 1) == 0x03 &&
            mem_read8(i + 2) == 0x2E && mem_read8(i + 3) == 0x8B &&
            mem_read8(i + 4) == 0x0E &&
            mem_read8(i + 7) == 0x2E && mem_read8(i + 8) == 0x8B &&
            mem_read8(i + 9) == 0x16 &&
            mem_read8(i + 12) == 0xE9 &&
            mem_read8(i + 15) == 0xB4 && mem_read8(i + 16) == 0x00) {
            g_floppy_change_off = (int)(i + 16 - (0xF0000u + 0x100u));
            return;
        }
    }
}

// The mouse host stub lives at the traditional F000:C010 offset inside the
// writable page 31; its bytes are seeded by mem_init().
#define MOUSE_STUB_OFF 0xC010

static void install_mouse_stub(void)
{
    // The 0F 05; IRET bytes are part of g_rom_stub_page.
    mem_write16(0x33 * 4, MOUSE_STUB_OFF);
    mem_write16(0x33 * 4 + 2, 0xF000);
}

static void install_ems_stub(void)
{
    uint32_t base = (uint32_t)EMS_DRIVER_SEG << 4;
    for (int i = 0; i < 0x40; i++)
        mem_write8(base + (uint32_t)i, 0);
    static const char name[8] = { 'E', 'M', 'M', 'X', 'X', 'X', 'X', '0' };
    for (int i = 0; i < 8; i++)
        mem_write8(base + 0x0A + (uint32_t)i, (unsigned char)name[i]);
    mem_write8(base + EMS_DRIVER_OFF, 0xCF);
    mem_write16(0x67 * 4, EMS_DRIVER_OFF);
    mem_write16(0x67 * 4 + 2, EMS_DRIVER_SEG);
}

static void install_ps2_stub(void)
{
    uint32_t base = 0xF0000u + 0x2F00u;
    for (unsigned i = 0; i < sizeof(ps2_bios_stub); i++)
        mem_write8(base + i, ps2_bios_stub[i]);
    for (int i = 0; i < 8; i++)
        mem_write8(0xF0000u + 0x2F40u + (uint32_t)i, 0);
    mem_write16(0x74 * 4, 0x2F00);
    mem_write16(0x74 * 4 + 2, 0xF000);
}

void emu_int_init(void)
{
    patch_bda_rows();
    find_floppy_change();
    emu_video_install_bios_fonts();
    install_mouse_stub();
    install_ems_stub();
    install_ps2_stub();
    emu_ems_reset();
    emu_mouse_reset();
}

// ---------------------------------------------------------------------------
// Dispatch helpers
// ---------------------------------------------------------------------------
static int vector_is_stub(int vec, uint16_t seg, uint16_t off)
{
    uint16_t vseg = mem_read16((uint32_t)vec * 4 + 2);
    uint16_t voff = mem_read16((uint32_t)vec * 4);
    if ((vseg | voff) == 0)
        return 1;
    if (vseg == seg && voff == off)
        return 1;
    uint32_t addr = ((uint32_t)vseg << 4) + voff;
    uint8_t b0 = mem_read8(addr);
    if (b0 == 0xCF)
        return 1;
    if (b0 == 0x90 && mem_read8(addr + 1) == 0xCF)
        return 1;
    return 0;
}

static void ensure_mouse_vector(void)
{
    uint16_t off = mem_read16(0x33 * 4);
    uint16_t seg = mem_read16(0x33 * 4 + 2);
    if ((seg | off) == 0 || vector_is_stub(0x33, 0xF000, MOUSE_STUB_OFF)) {
        mem_write16(0x33 * 4, MOUSE_STUB_OFF);
        mem_write16(0x33 * 4 + 2, 0xF000);
    }
}

int emu_int10(void)
{
    return emu_video_int10();
}

int emu_int11(void)
{
    // One parallel port at 0x378 (bits 14-15), plus the coprocessor bit.
    unsigned short eq = mem_read16(0x410);
    if ((eq & 0xC000) == 0)
        eq |= 0x4000;
    eq |= 0x0004;
    if (mem_read16(0x408) == 0)
        mem_write16(0x408, 0x0378);
    mem_write16(0x410, eq);
    regs16[REG_AX] = eq;
    return 1;
}

int emu_int15(void)
{
    return emu_mouse_int15();
}

int emu_int21(void)
{
    if (regs8[REG_AH] == 0x02 && regs8[REG_DL] == 0x07)
        emu_sound_beep();

    if (regs8[REG_AH] == 0x35 && regs8[REG_AL] == 0x67) {
        seg_set(REG_ES, EMS_DRIVER_SEG);
        regs16[REG_BX] = EMS_DRIVER_OFF;
        return 1;
    }
    if (g_dos_spoof && regs8[REG_AH] == 0x30) {
        regs8[REG_AL] = g_dos_major;
        regs8[REG_AH] = g_dos_minor;
        regs8[REG_BH] = 0;
        regs8[REG_BL] = 0;
        return 1;
    }
    if (g_dos_spoof && regs16[REG_AX] == 0x3306) {
        regs8[REG_BL] = g_dos_major;
        regs8[REG_BH] = g_dos_minor;
        return 1;
    }
    if (regs8[REG_AH] == 0x4B) {
        // Before a DOS EXEC: remember IRQ vectors and repair an empty INT 33.
        emu_sound_sample_irq_vectors();
        ensure_mouse_vector();
    }
    return 0;
}

int emu_int2f(void)
{
    // XMS installation check: report "not installed" and swallow the call so
    // DOS/programs do not jump through an empty INT 2F vector.
    if (regs16[REG_AX] == 0x4300) {
        regs8[REG_AL] = 0;
        return 1;
    }
    return 0;
}

int emu_int33(void)
{
    if (!vector_is_stub(0x33, 0xF000, MOUSE_STUB_OFF))
        return 0;
    emu_mouse_int33();
    return 1;
}

int emu_int67(void)
{
    if (!vector_is_stub(0x67, EMS_DRIVER_SEG, EMS_DRIVER_OFF))
        return 0;
    emu_ems_int67();
    return 1;
}
