// ============================================================================
// LIM EMS 4.0 subset with an 8-page (128 KB) backing pool
// ----------------------------------------------------------------------------
// Mapping is direct: the E000 physical frame is decoded by emu_ems_access()
// into the pool instead of copying pages in/out. The four EGA/VGA planes now
// occupy A0000-DFFFF (64 KB each), so the pool lives in external SRAM at
// 0xE0000..0xFFFFF (128 KB), after plane 3.
// ============================================================================
#include <string.h>
#include "stm86.h"
#include "mem_map.h"
#include "emu_ems.h"

#define EMS_POOL_BASE   (EXT_SRAM_BASE + 0xE0000u)
#define EMS_PAGE_SIZE   0x4000u
#define EMS_TOTAL_PAGES 8
#define EMS_PHYS_PAGES  4
#define EMS_MAX_HANDLES 16

typedef struct {
    uint8_t used;
    uint8_t first;
    uint16_t count;
} ems_handle_t;

typedef struct {
    uint8_t handle;
    uint8_t logical;
} ems_slot_t;

static uint8_t *const g_pool = (uint8_t *)EMS_POOL_BASE;
static uint8_t g_used[EMS_TOTAL_PAGES];
static ems_handle_t g_handles[EMS_MAX_HANDLES];
static ems_slot_t g_map[EMS_PHYS_PAGES];
static ems_slot_t g_saved[EMS_PHYS_PAGES];
static uint8_t g_names[EMS_MAX_HANDLES][8];
static int g_open_handles;

// Derived backing pointers for the four physical pages. Rebuilt whenever the
// mapping or a handle changes, so the byte access path is a range check plus
// one load/store instead of re-validating handle/logical/count every byte.
static uint8_t *g_slot_base[EMS_PHYS_PAGES];

static void refresh_slot(int phys)
{
    int h = g_map[phys].handle;
    int logical = g_map[phys].logical;
    if (h <= 0 || h >= EMS_MAX_HANDLES || !g_handles[h].used ||
        logical >= g_handles[h].count) {
        g_slot_base[phys] = 0;
        return;
    }
    g_slot_base[phys] = g_pool +
        ((uint32_t)g_handles[h].first + (uint32_t)logical) * EMS_PAGE_SIZE;
}

static void refresh_all_slots(void)
{
    for (int p = 0; p < EMS_PHYS_PAGES; p++)
        refresh_slot(p);
}

static int free_pages(void)
{
    int n = 0;
    for (int i = 0; i < EMS_TOTAL_PAGES; i++)
        if (!g_used[i]) n++;
    return n;
}

int emu_ems_total_pages(void) { return EMS_TOTAL_PAGES; }
int emu_ems_free_pages(void)  { return free_pages(); }

void emu_ems_init(void)
{
    memset(g_pool, 0, EMS_TOTAL_PAGES * EMS_PAGE_SIZE);
    emu_ems_reset();
}

void emu_ems_reset(void)
{
    memset(g_used, 0, sizeof(g_used));
    memset(g_handles, 0, sizeof(g_handles));
    memset(g_map, 0, sizeof(g_map));
    memset(g_saved, 0, sizeof(g_saved));
    memset(g_names, 0, sizeof(g_names));
    g_open_handles = 0;
    refresh_all_slots();
}

int emu_ems_access(unsigned int addr, int write, unsigned char *value)
{
    if (addr < 0xE0000u || addr >= 0xF0000u)
        return 0;
    unsigned int rel = addr - 0xE0000u;
    int phys = (int)(rel >> 14);
    unsigned int off = rel & 0x3FFF;
    uint8_t *p = g_slot_base[phys];
    if (!p) {
        if (!write && value)
            *value = 0xFF;
        return 1;
    }
    p += off;
    if (write) {
        if (value)
            *p = *value;
    } else if (value) {
        *value = *p;
    }
    return 1;
}

static void set_mapping(int phys, int handle, int logical)
{
    if (phys < 0 || phys >= EMS_PHYS_PAGES)
        return;
    g_map[phys].handle = (uint8_t)handle;
    g_map[phys].logical = (uint8_t)logical;
    refresh_slot(phys);
}

static int allocate(int pages)
{
    if (pages <= 0 || pages > free_pages())
        return -1;
    int handle = -1;
    for (int i = 1; i < EMS_MAX_HANDLES; i++) {
        if (!g_handles[i].used) {
            handle = i;
            break;
        }
    }
    if (handle < 0)
        return -1;
    int start = -1;
    for (int i = 0; i + pages <= EMS_TOTAL_PAGES; i++) {
        int ok = 1;
        for (int j = 0; j < pages; j++) {
            if (g_used[i + j]) {
                ok = 0;
                i += j;
                break;
            }
        }
        if (ok) {
            start = i;
            break;
        }
    }
    if (start < 0)
        return -1;
    for (int j = 0; j < pages; j++)
        g_used[start + j] = 1;
    g_handles[handle].used = 1;
    g_handles[handle].first = (uint8_t)start;
    g_handles[handle].count = (uint16_t)pages;
    memset(g_names[handle], 0, 8);
    g_open_handles++;
    refresh_all_slots();
    return handle;
}

static void deallocate(int handle)
{
    if (handle <= 0 || handle >= EMS_MAX_HANDLES || !g_handles[handle].used)
        return;
    for (int p = 0; p < EMS_PHYS_PAGES; p++) {
        if (g_map[p].handle == handle) {
            g_map[p].handle = 0;
            g_map[p].logical = 0;
        }
    }
    for (int i = 0; i < g_handles[handle].count; i++)
        g_used[g_handles[handle].first + i] = 0;
    g_handles[handle].used = 0;
    g_handles[handle].first = 0;
    g_handles[handle].count = 0;
    if (g_open_handles > 0)
        g_open_handles--;
    refresh_all_slots();
}

int emu_ems_int67(void)
{
    uint8_t ah = regs8[REG_AH];
    uint8_t al = regs8[REG_AL];

    switch (ah) {
    case 0x40:
        regs8[REG_AH] = 0;
        return 1;
    case 0x41:
        regs16[REG_BX] = EMS_FRAME_SEG;
        regs8[REG_AH] = 0;
        return 1;
    case 0x42:
        regs16[REG_BX] = EMS_TOTAL_PAGES;
        regs16[REG_DX] = (unsigned short)free_pages();
        regs8[REG_AH] = 0;
        return 1;
    case 0x43: {
        int pages = regs16[REG_BX];
        int handle = allocate(pages);
        if (handle < 0) {
            regs8[REG_AH] = (uint8_t)(pages > free_pages() ? 0x88 : 0x85);
            return 1;
        }
        regs16[REG_DX] = (unsigned short)handle;
        regs8[REG_AH] = 0;
        return 1;
    }
    case 0x44: {
        int phys = al;
        int logical = regs16[REG_BX];
        int handle = regs16[REG_DX];
        if (phys < 0 || phys >= EMS_PHYS_PAGES) {
            regs8[REG_AH] = 0x8B;
            return 1;
        }
        if (handle == 0) {
            set_mapping(phys, 0, 0);
            regs8[REG_AH] = 0;
            return 1;
        }
        if (handle < 0 || handle >= EMS_MAX_HANDLES || !g_handles[handle].used) {
            regs8[REG_AH] = 0x83;
            return 1;
        }
        if (logical < 0 || logical >= g_handles[handle].count) {
            regs8[REG_AH] = 0x8A;
            return 1;
        }
        set_mapping(phys, handle, logical);
        regs8[REG_AH] = 0;
        return 1;
    }
    case 0x45: {
        int handle = regs16[REG_DX];
        if (handle <= 0 || handle >= EMS_MAX_HANDLES || !g_handles[handle].used) {
            regs8[REG_AH] = 0x83;
            return 1;
        }
        deallocate(handle);
        regs8[REG_AH] = 0;
        return 1;
    }
    case 0x46:
        regs16[REG_AX] = 0x0040;
        return 1;
    case 0x47:
        memcpy(g_saved, g_map, sizeof(g_map));
        regs8[REG_AH] = 0;
        return 1;
    case 0x48:
        for (int p = 0; p < EMS_PHYS_PAGES; p++) {
            int handle = g_saved[p].handle;
            if (handle > 0 && (handle >= EMS_MAX_HANDLES || !g_handles[handle].used))
                set_mapping(p, 0, 0);
            else
                set_mapping(p, handle, g_saved[p].logical);
        }
        regs8[REG_AH] = 0;
        return 1;
    case 0x4B:
        regs16[REG_BX] = (unsigned short)g_open_handles;
        regs8[REG_AH] = 0;
        return 1;
    case 0x4C: {
        // Get pages allocated to a handle.
        int handle = regs16[REG_DX];
        if (handle <= 0 || handle >= EMS_MAX_HANDLES || !g_handles[handle].used) {
            regs8[REG_AH] = 0x83;
            return 1;
        }
        regs16[REG_BX] = g_handles[handle].count;
        regs8[REG_AH] = 0;
        return 1;
    }
    case 0x4D: {
        // Get Pages and Handles: fill ES:DI with (handle, pages) pairs.
        // MEM.EXE uses this to enumerate active EMS handles.
        uint32_t seg = ((uint32_t)regs16[REG_ES] << 4) + regs16[REG_DI];
        int n = 0;
        for (int h = 1; h < EMS_MAX_HANDLES; h++) {
            if (!g_handles[h].used)
                continue;
            mem_write16(seg + (uint32_t)n * 4, (unsigned short)h);
            mem_write16(seg + (uint32_t)n * 4 + 2, g_handles[h].count);
            n++;
        }
        regs16[REG_BX] = (unsigned short)n;
        regs8[REG_AH] = 0;
        return 1;
    }
    case 0x4E: {
        int handle = regs16[REG_DX];
        if (handle <= 0 || handle >= EMS_MAX_HANDLES || !g_handles[handle].used) {
            regs8[REG_AH] = 0x83;
            return 1;
        }
        uint32_t eseg = ((uint32_t)regs16[REG_ES] << 4) + regs16[REG_DI];
        uint32_t dseg = ((uint32_t)regs16[REG_DS] << 4) + regs16[REG_SI];
        if (al == 1 || al == 2) {
            for (int p = 0; p < EMS_PHYS_PAGES; p++) {
                unsigned int v = mem_read16(dseg + (uint32_t)p * 2);
                set_mapping(p, v == 0xFFFF ? 0 : handle, v == 0xFFFF ? 0 : (int)v);
            }
        }
        if (al == 0 || al == 2) {
            for (int p = 0; p < EMS_PHYS_PAGES; p++) {
                unsigned int v = 0xFFFF;
                if (g_map[p].handle == handle)
                    v = g_map[p].logical;
                mem_write16(eseg + (uint32_t)p * 2, (unsigned short)v);
            }
        }
        regs8[REG_AH] = 0;
        return 1;
    }
    case 0x53: {
        int handle = regs16[REG_DX];
        if (handle <= 0 || handle >= EMS_MAX_HANDLES || !g_handles[handle].used) {
            regs8[REG_AH] = 0x83;
            return 1;
        }
        if (al == 0) {
            uint32_t seg = ((uint32_t)regs16[REG_ES] << 4) + regs16[REG_DI];
            for (int i = 0; i < 8; i++)
                mem_write8(seg + (uint32_t)i, g_names[handle][i]);
        } else if (al == 1) {
            uint32_t seg = ((uint32_t)regs16[REG_DS] << 4) + regs16[REG_SI];
            for (int i = 0; i < 8; i++)
                g_names[handle][i] = mem_read8(seg + (uint32_t)i);
        }
        regs8[REG_AH] = 0;
        return 1;
    }
    case 0x54:
        // 54h/02h: get total number of EMM handles.
        if (al == 0x02) {
            regs16[REG_BX] = EMS_MAX_HANDLES;
            regs8[REG_AH] = 0;
            return 1;
        }
        regs8[REG_AH] = 0x84;
        return 1;
    case 0x58: {
        uint32_t seg = ((uint32_t)regs16[REG_ES] << 4) + regs16[REG_DI];
        for (int p = 0; p < EMS_PHYS_PAGES; p++) {
            mem_write8(seg + (uint32_t)p * 4, EMS_FRAME_SEG & 0xFF);
            mem_write8(seg + (uint32_t)p * 4 + 1, EMS_FRAME_SEG >> 8);
            mem_write8(seg + (uint32_t)p * 4 + 2, (unsigned char)p);
            mem_write8(seg + (uint32_t)p * 4 + 3, 0);
        }
        regs16[REG_CX] = EMS_PHYS_PAGES;
        regs8[REG_AH] = 0;
        return 1;
    }
    default:
        regs8[REG_AH] = 0x84;
        return 1;
    }
}
