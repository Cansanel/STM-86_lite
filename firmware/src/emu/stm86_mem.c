// ============================================================================
// STM86 - STM32F429 stage-2 paged memory
// ----------------------------------------------------------------------------
// 32 x 32 KB pages:
//   page 0      : internal SRAM hot block (0x00000-0x07FFF)
//   page 1..22  : external FMC SRAM
//   page 23     : CCM video block (0xB8000-0xBFFFF)
//   page 24..29 : external FMC SRAM (repurposed: C0000-EFFFF is open bus /
//                 EMS frame; the physical bytes hold EGA planes 2/3 at
//                 C0000/D0000 and the EMS pool at E0000-FFFFF)
//   page 30     : internal SRAM BIOS block (0xF0000-0xF7FFF)
//   page 31     : internal SRAM BIOS font/stub page (0xF8000-0xFFFFF)
// The register file at 0xF0000-0xF003F stays overlaid on regs8[].
// ============================================================================

#include "stm86.h"
#include "mem_map.h"
#include "emu_serial.h"
#include "emu_video.h"
#include "emu_ems.h"
#include "rom_fonts.h"

uint8_t *const g_ext_sram = (uint8_t *)EXT_SRAM_BASE;

__attribute__((section(".hot_low"), aligned(32)))
uint8_t g_hot_low[0x8000];

__attribute__((section(".hot_bios"), aligned(32)))
uint8_t g_hot_bios[0x8000];

__attribute__((section(".hot_page31"), aligned(32)))
uint8_t g_hot_page31[0x8000];

__attribute__((section(".ccm_video"), aligned(32)))
uint8_t g_video_block[0x8000];

// The block table and page table are touched by every guest memory access.
// The spare CCM is core-coupled and does not share the SRAM bus matrix with
// the FMC/DMA paths, so they live there (startup zeroes .ccm; mem_cache_init
// fills every entry before the guest runs).
__attribute__((section(".ccm"), aligned(4)))
uint8_t *g_page[MEMORY_BLOCK_COUNT];

__attribute__((section(".ccm"), aligned(4)))
uint32_t g_blk4k[MEMORY_BLOCK4K_COUNT];

__attribute__((section(".ccm"), aligned(4)))
volatile uint32_t g_code_hint_blk = 0xFFFFFFFFu;

// ----------------------------------------------------------------------------
// 4 KB block table + 20-slot hot-code cache
// ----------------------------------------------------------------------------
// Only 0x08000-0x9FFFF is cacheable. Seven slots live in the spare 28 KB of
// CCM (the video block uses the first 32 KB); thirteen slots fill the 52 KB
// HOT_CACHE. Both are 0-wait on-chip RAM, so they form one unified LRU pool;
// CCM just adds capacity without spending SRAM.
#define CACHE_CCM_SLOTS  7
#ifndef EMU_CACHE_SRAM_SLOTS
#define EMU_CACHE_SRAM_SLOTS 13
#endif
#define CACHE_SRAM_SLOTS EMU_CACHE_SRAM_SLOTS
#define CACHE_SLOT_COUNT (CACHE_CCM_SLOTS + CACHE_SRAM_SLOTS)

#if CACHE_CCM_SLOTS > 0
__attribute__((section(".ccm"), aligned(32)))
static uint8_t g_cache_ccm[CACHE_CCM_SLOTS][MEMORY_BLOCK4K_SIZE];
#endif

__attribute__((section(".hot_cache"), aligned(32)))
static uint8_t g_cache_sram[CACHE_SRAM_SLOTS][MEMORY_BLOCK4K_SIZE];

static uint8_t *g_slot_ptr[CACHE_SLOT_COUNT];
static uint16_t g_slot_blk[CACHE_SLOT_COUNT];
static uint32_t g_slot_tick[CACHE_SLOT_COUNT];
static uint32_t g_lru_clock;
// Direct block -> slot+1 index (0 = not cached) so a cache hit is one lookup
// instead of scanning all slots.
static uint8_t g_blk_slot[MEMORY_BLOCK4K_COUNT];

// Debug/tuning hooks (readable from the Renode monitor).
volatile uint32_t g_cache_slot_limit = CACHE_SLOT_COUNT;
volatile uint32_t g_cache_hits;
volatile uint32_t g_cache_misses;
volatile uint32_t g_cache_fills;
volatile uint32_t g_cache_reset_req;
volatile uint16_t g_blk_hint_count[MEMORY_BLOCK4K_COUNT];

static uint8_t *canonical_ptr(unsigned int addr)
{
    if (addr < 0x8000u)
        return g_hot_low + addr;
    if (addr >= 0xB8000u && addr < 0xC0000u)
        return g_video_block + (addr - 0xB8000u);
    if (addr >= 0xF0000u && addr < 0xF8000u)
        return g_hot_bios + (addr - 0xF0000u);
    if (addr >= 0xF8000u && addr < 0x100000u)
        return g_hot_page31 + (addr - 0xF8000u);
    return g_ext_sram + addr;
}

// Canonical block entry. Page 31 is ordinary writable internal SRAM now, so
// all blocks resolve to their backing pointer with no permission flags.
static uint32_t block_entry(unsigned int addr)
{
    return (uint32_t)canonical_ptr(addr);
}

void mem_cache_init(void)
{
#if CACHE_CCM_SLOTS > 0
    for (int s = 0; s < CACHE_CCM_SLOTS; s++)
        g_slot_ptr[s] = g_cache_ccm[s];
#endif
    for (int s = 0; s < CACHE_SRAM_SLOTS; s++)
        g_slot_ptr[CACHE_CCM_SLOTS + s] = g_cache_sram[s];

    for (unsigned int b = 0; b < MEMORY_BLOCK4K_COUNT; b++) {
        g_blk4k[b] = block_entry(b << 12);
        g_blk_hint_count[b] = 0;
        g_blk_slot[b] = 0;
    }
    for (int s = 0; s < CACHE_SLOT_COUNT; s++) {
        g_slot_blk[s] = 0xFFFFu;
        g_slot_tick[s] = 0;
    }
    g_lru_clock = 0;
    g_cache_hits = g_cache_misses = g_cache_fills = 0;
    g_code_hint_blk = 0xFFFFFFFFu;
}

uint32_t mem_cache_swap_count(void)
{
    return g_cache_fills;
}

static void slot_evict(int s)
{
    uint16_t blk = g_slot_blk[s];
    if (blk == 0xFFFFu)
        return;
    g_blk4k[blk] = block_entry((unsigned int)blk << 12);
    g_blk_slot[blk] = 0;
    g_slot_blk[s] = 0xFFFFu;
}

static void slot_fill(int s, uint16_t blk)
{
    slot_evict(s);
    memcpy(g_slot_ptr[s], canonical_ptr((unsigned int)blk << 12),
           MEMORY_BLOCK4K_SIZE);
    g_slot_blk[s] = blk;
    g_blk_slot[blk] = (uint8_t)(s + 1);
    g_blk4k[blk] = (uint32_t)g_slot_ptr[s] | MEM_BLK_CACHED;
    g_slot_tick[s] = ++g_lru_clock;
    g_cache_fills++;
}

// Fully-associative LRU over all slots. Called only when CS:IP enters a new
// 4 KB code block, so the 10-entry scan is off the per-instruction path.
void mem_cache_hint_code(unsigned int addr)
{
    if (addr < 0x8000u || addr >= 0xA0000u)
        return;

    if (__builtin_expect(g_cache_reset_req != 0, 0)) {
        g_cache_reset_req = 0;
        for (int s = 0; s < CACHE_SLOT_COUNT; s++) {
            if (g_slot_blk[s] != 0xFFFFu)
                slot_evict(s);
            g_slot_tick[s] = 0;
        }
        for (unsigned int b = 0; b < MEMORY_BLOCK4K_COUNT; b++)
            g_blk_hint_count[b] = 0;
        g_lru_clock = 0;
        g_cache_hits = g_cache_misses = g_cache_fills = 0;
        g_code_hint_blk = 0xFFFFFFFFu;
    }

    uint16_t blk = (uint16_t)(addr >> 12);
    if (g_blk_hint_count[blk] != 0xFFFFu)
        g_blk_hint_count[blk]++;

    unsigned int limit = g_cache_slot_limit;
    if (limit == 0 || limit > CACHE_SLOT_COUNT)
        limit = CACHE_SLOT_COUNT;

    uint8_t si = g_blk_slot[blk];
    if (si != 0) {
        unsigned int s = (unsigned int)(si - 1);
        g_slot_tick[s] = ++g_lru_clock;
        g_cache_hits++;
        return;
    }

    g_cache_misses++;
    unsigned int victim = 0;
    for (unsigned int s = 1; s < limit; s++) {
        if (g_slot_tick[s] < g_slot_tick[victim])
            victim = s;
    }
    slot_fill((int)victim, blk);
}

// Bulk writes (disk load, snapshot restore, REP MOVS) write the canonical backing
// directly, so any overlapping cache slot must be dropped first.
void mem_cache_invalidate(unsigned int addr, unsigned int len)
{
    if (len == 0)
        return;

    unsigned int end = addr + len;
    if (end < addr)
        end = MEMORY_SIZE;

    for (int s = 0; s < CACHE_SLOT_COUNT; s++) {
        uint16_t blk = g_slot_blk[s];
        if (blk == 0xFFFFu)
            continue;
        unsigned int start = (unsigned int)blk << 12;
        if (addr < start + MEMORY_BLOCK4K_SIZE && start < end) {
            if (blk == (uint16_t)g_code_hint_blk)
                g_code_hint_blk = 0xFFFFFFFFu;
            slot_evict(s);
        }
    }
}

// Set by any guest write into the CGA/text window.
uint32_t g_video_write_seq = 0;

static unsigned char io_ports[IO_PORT_REAL_SIZE];

static void build_pages(void)
{
    for (int b = 0; b < MEMORY_BLOCK_COUNT; b++)
        g_page[b] = g_ext_sram + (uint32_t)b * MEMORY_BLOCK_SIZE;

    g_page[0]  = g_hot_low;
    g_page[23] = g_video_block;
    g_page[30] = g_hot_bios;
    g_page[31] = g_hot_page31;
}

void mem_init(void)
{
    build_pages();
    mem_cache_init();

    memset(g_ext_sram, 0, 0x100000);
    memset(g_hot_low, 0, sizeof(g_hot_low));
    memset(g_hot_bios, 0, sizeof(g_hot_bios));
    memset(g_hot_page31, 0, sizeof(g_hot_page31));
    memset(g_video_block, 0, sizeof(g_video_block));
    memset(io_ports, 0, sizeof(io_ports));
    g_video_write_seq = 0;

    // Page 31 is ordinary writable RAM; seed the BIOS font/stub blocks once
    // from the Flash constants. Guest writes afterwards behave like RAM.
    memcpy(g_hot_page31 + 0x4000, g_rom_stub_page, sizeof(g_rom_stub_page));
    memcpy(g_hot_page31 + 0x5000, g_rom_font_ega, sizeof(g_rom_font_ega));
    memcpy(g_hot_page31 + 0x6000, g_rom_font_vga, sizeof(g_rom_font_vga));
    memcpy(g_hot_page31 + 0x7000, g_rom_font_cga, sizeof(g_rom_font_cga));
}

void mem_cleanup(void)
{
}

unsigned char *mem_ptr(unsigned int addr)
{
    if (__builtin_expect(addr < MEMORY_SIZE, 1))
        return g_page[addr >> 15] + (addr & MEMORY_BLOCK_MASK);
    addr &= 0xFFFFF;
    return g_page[addr >> 15] + (addr & MEMORY_BLOCK_MASK);
}

// C0000-EFFFF is ROM/open-bus space on a PC/XT-class 8086 system; the physical
// FMC bytes there are reused for EGA plane 3 and the EMS page pool. Guest
// accesses must not touch them directly.
static int scratch_window(unsigned int addr)
{
    return addr >= 0xC0000u && addr < 0xF0000u;
}

static int video_window(unsigned int addr)
{
    return addr >= 0xA0000u && addr < 0xB0000u;
}

// ----------------------------------------------------------------------------
// 8-bit access
// ----------------------------------------------------------------------------
// Page 0..19 (0x00000-0x9FFFF) is plain SRAM: no overlay, no special window.
// Anything above may hit one of the windows below or wrap at 1 MB, so it
// keeps the original (slower) decision tree.
unsigned char mem_read8(unsigned int addr)
{
    if (__builtin_expect(addr < 0xA0000u, 1))
        return *mem_blk4k_ptr(addr);

    if (__builtin_expect(addr >= MEMORY_SIZE, 0))
        addr &= 0xFFFFF;
    if (addr < 0xA0000u)
        return *mem_blk4k_ptr(addr);

    if ((unsigned int)(addr - REGS_BASE) < REGS_SIZE) {
        cpu_flags_to_regs();
        return regs8[addr - REGS_BASE];
    }

    if (video_window(addr)) {
        unsigned char v;
        if (emu_video_read8(addr, &v))
            return v;
        return *mem_blk4k_ptr(addr);
    }
    if (scratch_window(addr)) {
        unsigned char v = 0xFF;
        emu_ems_access(addr, 0, &v);
        return v;
    }
    return *mem_blk4k_ptr(addr);
}

void mem_write8(unsigned int addr, unsigned char dat)
{
    if (__builtin_expect(addr < 0xA0000u, 1)) {
        uint32_t e = g_blk4k[addr >> 12];
        *((uint8_t *)(e & MEM_BLK_ADDR_MASK) + (addr & MEMORY_BLOCK4K_MASK)) = dat;
        if (__builtin_expect((e & MEM_BLK_CACHED) != 0, 0))
            g_ext_sram[addr] = dat;
        return;
    }

    if (__builtin_expect(addr >= MEMORY_SIZE, 0))
        addr &= 0xFFFFF;
    if (addr < 0xA0000u) {
        uint32_t e = g_blk4k[addr >> 12];
        *((uint8_t *)(e & MEM_BLK_ADDR_MASK) + (addr & MEMORY_BLOCK4K_MASK)) = dat;
        if (__builtin_expect((e & MEM_BLK_CACHED) != 0, 0))
            g_ext_sram[addr] = dat;
        return;
    }

    if ((unsigned int)(addr - REGS_BASE) < REGS_SIZE) {
        regs8[addr - REGS_BASE] = dat;
        cpu_flags_overlay_updated();
        return;
    }

    if (video_window(addr)) {
        if (emu_video_write8(addr, dat))
            return;
        *mem_blk4k_ptr(addr) = dat;
        g_video_write_seq++;
        g_video_write_bytes++;
        emu_video_note_write(addr);
        return;
    }
    if (scratch_window(addr)) {
        emu_ems_access(addr, 1, &dat);
        return;
    }

    uint32_t e = g_blk4k[addr >> 12];
    *((uint8_t *)(e & MEM_BLK_ADDR_MASK) + (addr & MEMORY_BLOCK4K_MASK)) = dat;
    unsigned int page = addr >> 15;
    if (page == 20 || page == 21 || page == 22 || page == 23) {
        g_video_write_seq++;
        g_video_write_bytes++;
        emu_video_note_write(addr);
    }
}

// ----------------------------------------------------------------------------
// 16-bit access
// ----------------------------------------------------------------------------
// Aligned half-word accesses use one STRH/LDRH (one FMC bus cycle for the
// external SRAM); odd addresses fall back to two byte lanes. The caller must
// have checked that the word does not cross a 4 KB block.
static inline __attribute__((always_inline))
unsigned short read16_block(unsigned int addr)
{
    return mem_load16_linear(mem_blk4k_ptr(addr), addr);
}

static inline __attribute__((always_inline))
void write16_block(unsigned int addr, unsigned short dat)
{
    uint32_t e = g_blk4k[addr >> 12];
    uint8_t *p = (uint8_t *)(e & MEM_BLK_ADDR_MASK) + (addr & MEMORY_BLOCK4K_MASK);
    if (addr & 1u) {
        p[0] = (uint8_t)dat;
        p[1] = (uint8_t)(dat >> 8);
        if (__builtin_expect((e & MEM_BLK_CACHED) != 0, 0)) {
            g_ext_sram[addr] = (uint8_t)dat;
            g_ext_sram[addr + 1] = (uint8_t)(dat >> 8);
        }
    } else {
        *(uint16_t *)p = dat;
        if (__builtin_expect((e & MEM_BLK_CACHED) != 0, 0))
            *(uint16_t *)(g_ext_sram + addr) = dat;
    }
}

unsigned short mem_read16(unsigned int addr)
{
    if (__builtin_expect(addr < 0x9FFFFu, 1) &&
        __builtin_expect((addr & MEMORY_BLOCK4K_MASK) != MEMORY_BLOCK4K_MASK, 1))
        return read16_block(addr);

    // Both bytes wrap independently (original behaviour), so wrap first and
    // keep the wrapped address for the rest of the decision tree.
    if (__builtin_expect(addr >= MEMORY_SIZE, 0))
        addr &= 0xFFFFF;

    if (__builtin_expect((unsigned int)(addr - REGS_BASE) < REGS_SIZE - 1, 0)) {
        unsigned int off = addr - REGS_BASE;
        cpu_flags_to_regs();
        return (unsigned short)(regs8[off] | (regs8[off + 1] << 8));
    }

    // Pages 0..19, 22..23 (B0000-BFFFF) and 30..31 (BIOS + font page) are
    // linear SRAM. Pages 20/21 (CGA window) and 24..29 (open bus / EMS) go
    // through the byte accessors.
    unsigned int page = addr >> 15;
    int linear = page <= 19 || page == 22 || page == 23 || page >= 30;
    if (__builtin_expect(linear && (addr & MEMORY_BLOCK4K_MASK) != MEMORY_BLOCK4K_MASK, 1))
        return read16_block(addr);

    // Planar EGA/VGA: one CPU read loads the latches from the first byte;
    // the second byte is returned without reloading them.
    unsigned short v;
    if (emu_video_read16(addr, &v))
        return v;

    return (unsigned short)(mem_read8(addr) | ((unsigned short)mem_read8(addr + 1) << 8));
}

void mem_write16(unsigned int addr, unsigned short dat)
{
    if (__builtin_expect(addr < 0x9FFFFu, 1) &&
        __builtin_expect((addr & MEMORY_BLOCK4K_MASK) != MEMORY_BLOCK4K_MASK, 1)) {
        write16_block(addr, dat);
        return;
    }

    if (__builtin_expect(addr >= MEMORY_SIZE, 0))
        addr &= 0xFFFFF;

    if (__builtin_expect((unsigned int)(addr - REGS_BASE) < REGS_SIZE - 1, 0)) {
        unsigned int off = addr - REGS_BASE;
        regs8[off] = (unsigned char)(dat & 0xFF);
        regs8[off + 1] = (unsigned char)(dat >> 8);
        cpu_flags_overlay_updated();
        return;
    }

    unsigned int page = addr >> 15;
    int linear = page <= 19 || page == 22 || page == 23 || page >= 30;
    if (__builtin_expect(linear && (addr & MEMORY_BLOCK4K_MASK) != MEMORY_BLOCK4K_MASK, 1)) {
        write16_block(addr, dat);
        if (page == 22 || page == 23) {
            g_video_write_seq++;
            g_video_write_bytes += 2;
            emu_video_note_write_range(addr, 2);
        }
        return;
    }

    if (emu_video_write16(addr, dat))
        return;
    mem_write8(addr, (unsigned char)(dat & 0xFF));
    mem_write8(addr + 1, (unsigned char)(dat >> 8));
}

// ----------------------------------------------------------------------------
// I/O ports
// ----------------------------------------------------------------------------
unsigned char emu_kbd_io_read(unsigned int port, unsigned char raw);

unsigned char io_read8(unsigned int addr)
{
    unsigned int a = addr & (IO_PORT_REAL_SIZE - 1);
    unsigned char v = io_ports[a];

    if (a >= 0x3B0 && a <= 0x3DF) {
        v = emu_video_io_read(a, v);
        // The 8086tiny BIOS mirrors direct B800 text writes to a host ANSI
        // terminal whenever port 0x3B8 reports "text mode". This firmware renders
        // video memory itself, so keep the mirror idle.
        if (a == 0x3B8)
            v |= 0x02;
        return v;
    }
    v = emu_sound_io_read(a, v);

    if (a == 0x60 || a == 0x64)
        v = emu_kbd_io_read(a, v);

    if (a >= 0x3F8 && a <= 0x3FF)
        v = emu_serial_io_read(a, v);
    return v;
}

unsigned short io_read16(unsigned int addr)
{
    unsigned int a = addr & (IO_PORT_REAL_SIZE - 1);
    unsigned int b = (addr + 1) & (IO_PORT_REAL_SIZE - 1);
    return (unsigned short)(io_read8(a) | (io_read8(b) << 8));
}

// Raw port latch read with no side effects. Some peripherals advance state on
// a read (the VGA DAC data port 0x3C9 increments index/component), so reading
// a port just to record op_dest before an OUT would corrupt them.
unsigned char io_raw_read8(unsigned int addr)
{
    return io_ports[addr & (IO_PORT_REAL_SIZE - 1)];
}

unsigned short io_raw_read16(unsigned int addr)
{
    unsigned int a = addr & (IO_PORT_REAL_SIZE - 1);
    unsigned int b = (addr + 1) & (IO_PORT_REAL_SIZE - 1);
    return (unsigned short)(io_ports[a] | (io_ports[b] << 8));
}

void io_write8(unsigned int addr, unsigned char dat)
{
    unsigned int a = addr & (IO_PORT_REAL_SIZE - 1);
    io_ports[a] = dat;
    if (a >= 0x3B0 && a <= 0x3DF) {
        emu_video_io_write(a, dat);
        return;
    }
    emu_sound_io_write(a, dat);
    if (a >= 0x3F8 && a <= 0x3FF)
        emu_serial_io_write(a, dat);
}

void io_write16(unsigned int addr, unsigned short dat)
{
    io_write8(addr, (unsigned char)(dat & 0xFF));
    io_write8(addr + 1, (unsigned char)(dat >> 8));
}

void io_state_save(unsigned char *buf)
{
    memcpy(buf, io_ports, sizeof(io_ports));
}

void io_state_load(const unsigned char *buf)
{
    memcpy(io_ports, buf, sizeof(io_ports));
}

// ----------------------------------------------------------------------------
// Bulk transfers (page-aware)
// ----------------------------------------------------------------------------
static int bulk_special(unsigned int addr, unsigned int len)
{
    unsigned int end = addr + len;
    if (addr < 0xB0000u && end > 0xA0000u)
        return 1;
    if (addr < 0xF0000u && end > 0xC0000u)
        return 1;
    return 0;
}

void mem_block_write(unsigned int addr, const unsigned char *buf, unsigned int len)
{
    // Bulk writers target the canonical backing; drop any overlapping hot
    // cache slot first so later reads see the new contents.
    if (addr < MEMORY_SIZE)
        mem_cache_invalidate(addr, len);

    while (len) {
        unsigned int chunk;
        if (addr >= MEMORY_SIZE) addr &= 0xFFFFF;

        if (addr >= REGS_BASE && addr < REGS_BASE + REGS_SIZE) {
            chunk = REGS_SIZE - (addr - REGS_BASE);
            if (chunk > len) chunk = len;
            cpu_flags_to_regs();
            memcpy(&regs8[addr - REGS_BASE], buf, chunk);
            cpu_flags_overlay_updated();
        } else if (bulk_special(addr, len)) {
            // Route planar VRAM / open-bus windows byte by byte.
            chunk = 1;
            mem_write8(addr, buf[0]);
        } else {
            // Resolve per 4 KB block.
            chunk = MEMORY_BLOCK4K_SIZE - (addr & MEMORY_BLOCK4K_MASK);
            if (chunk > len) chunk = len;
            uint32_t e = g_blk4k[addr >> 12];
            memcpy((uint8_t *)(e & MEM_BLK_ADDR_MASK) +
                   (addr & MEMORY_BLOCK4K_MASK), buf, chunk);
            unsigned int page = addr >> 15;
            if (page == 20 || page == 21 || page == 22 || page == 23) {
                g_video_write_seq++;
                g_video_write_bytes += chunk;
                emu_video_note_write_range(addr, chunk);
            }
        }
        addr += chunk;
        buf += chunk;
        len -= chunk;
    }
}

void mem_block_read(unsigned int addr, unsigned char *buf, unsigned int len)
{
    while (len) {
        unsigned int chunk;
        if (addr >= MEMORY_SIZE) addr &= 0xFFFFF;

        if (addr >= REGS_BASE && addr < REGS_BASE + REGS_SIZE) {
            chunk = REGS_SIZE - (addr - REGS_BASE);
            if (chunk > len) chunk = len;
            cpu_flags_to_regs();
            memcpy(buf, &regs8[addr - REGS_BASE], chunk);
        } else if (bulk_special(addr, len)) {
            chunk = 1;
            buf[0] = mem_read8(addr);
        } else {
            chunk = MEMORY_BLOCK4K_SIZE - (addr & MEMORY_BLOCK4K_MASK);
            if (chunk > len) chunk = len;
            memcpy(buf, mem_blk4k_ptr(addr), chunk);
        }
        addr += chunk;
        buf += chunk;
        len -= chunk;
    }
}

void mem_copy_to(unsigned int addr, const unsigned char *buf, unsigned int len)
{
    mem_block_write(addr, buf, len);
}

void mem_copy_from(unsigned int addr, unsigned char *buf, unsigned int len)
{
    mem_block_read(addr, buf, len);
}
