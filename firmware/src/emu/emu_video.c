// ============================================================================
// Emulated display adapters: MDA / Hercules / CGA / EGA / VGA / MCGA
// ----------------------------------------------------------------------------
// Rendering samples the guest VRAM straight into the 320x240 ILI9341 panel
// (no frame buffer); unchanged panel rows are skipped by a per-row hash.
// EGA/VGA has four independent 64 KB planes at A0000/B0000/C0000/D0000.
// ============================================================================
#include <string.h>
#include "board.h"
#include "mem_map.h"
#include "bsp/bsp_lcd.h"
#include "stm86.h"
#include "emu.h"
#include "emu_video.h"
#include "emu_sound.h"
#include "emu_mouse.h"
#include "font_data.h"
#include "emu_osd.h"
#include "osk.h"
#include "../osd.h"

extern uint32_t g_video_write_seq;

// ILI9341 panel geometry. LCD_W/LCD_H stay as aliases used below.
#define PANEL_W LCD_PANEL_W
#define PANEL_H LCD_PANEL_H
#define LCD_W PANEL_W
#define LCD_H PANEL_H

// EGA/VGA has four independent 64 KB planes. They sit
// at A0000/B0000/C0000/D0000 in the CPU aperture, so a write/read-back anywhere
// in the 64 KB window hits real storage (memory probes in display drivers do
// this). The EMS pool starts right after plane 3 at E0000.
#define PLANE_SIZE 0x10000u
#define PLANE_STRIDE 0x10000u

enum {
    VT_TEXT = 0,
    VT_CGA2,
    VT_CGA1,
    VT_HGC,
    VT_PLANAR,
    VT_VGA256,
    VT_MCGA1
};

typedef struct {
    const uint16_t *rows;
    uint8_t w;
    uint8_t h;
} font_t;

static const font_t F_CGA8 = { EMU_FONT_CGA8, 8, 8 };
static const font_t F_MDA9 = { EMU_FONT_MDA9, 9, 14 };
static const font_t F_EGA8 = { EMU_FONT_EGA8, 8, 14 };
static const font_t F_VGA8 = { EMU_FONT_VGA8, 8, 16 };
static const font_t F_VGA9 = { EMU_FONT_VGA9, 9, 16 };

static const uint16_t g_cga16[16] = {
    0x0000, 0x0015, 0x0540, 0x0555, 0xA800, 0xA815, 0xAAA0, 0xAD55,
    0x52AA, 0x52BF, 0x57EA, 0x57FF, 0xFAAA, 0xFABF, 0xFFEA, 0xFFFF
};

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------
static int g_adapter_cfg = EMU_ADAPTER_AUTO;
static int g_active_adapter = EMU_ADAPTER_CGA;
static int g_type = VT_TEXT;
static int g_mode = 3;
static int g_cols = 80, g_rows = 25;
static int g_cell_w = 8, g_cell_h = 16;
static int g_src_w = 640, g_src_h = 400;
static int g_scale_x = 1, g_scale_y = 1;
static const font_t *g_font = &F_CGA8;
static uint32_t g_vram_base = 0xB8000;
static uint32_t g_page_size = 0x1000;
// Panel coordinate the source pixel (0,0) lands on; see recalc_view().
static int g_origin_x, g_origin_y;
static int g_cga_pal, g_cga_int, g_cga_bg;
static int g_blink_enabled = 1;
static int g_hgc_graphics;
static int g_mode_dirty = 1;
static int g_gfx_dirty = 1;
static int g_repair_done;
static uint32_t g_last_gfx_ms;

static uint8_t g_crtc[32], g_seq[8], g_gfx[16], g_attr[32], g_latch[4];
static int g_crtc_index, g_seq_index, g_gfx_index, g_attr_index;
static int g_attr_flipflop;
static int g_dac_index, g_dac_comp;
static uint8_t g_dac_mask = 0xFF;
static uint8_t g_dac[256][3];
// DAC -> RGB565 LUT (mode 13h). CCM is fully used by the guest video block and
// the panel shadow, so the table lives in SRAM3 (also zero-wait-state).
static uint16_t g_dac565[256];
static int g_dac565_valid;

// Cached effective planar parameters. Every A0000 planar byte write/read used
// to re-read and re-decode the sequencer/graphics registers; Windows GDI does
// millions of those, so unpack them once when the ports change.
extern uint8_t g_video_block[0x8000];
typedef struct {
    uint8_t map_mask, wmode, set_reset, enable_sr, rotate, alu, bit_mask;
    uint8_t odd_even;
    uint8_t read_mode, compare, dont_care, read_plane;
    uint8_t fast_direct;            // mode 0, all planes, full byte path
} planar_cfg_t;
static planar_cfg_t g_pc;
static int g_planar_bpr;
static uint32_t g_planar_magic;
static int g_last_row = -1;

static void planar_cfg_update(void)
{
    g_pc.map_mask = (uint8_t)(g_seq[2] & 0x0F);
    g_pc.wmode = (uint8_t)(g_gfx[5] & 3);
    g_pc.set_reset = g_gfx[0];
    g_pc.enable_sr = g_gfx[1];
    g_pc.rotate = (uint8_t)(g_gfx[3] & 7);
    g_pc.alu = (uint8_t)((g_gfx[3] >> 3) & 3);
    g_pc.bit_mask = g_gfx[8];
    g_pc.odd_even = (g_seq[4] & 0x04) == 0 ? 1 : 0;
    g_pc.read_mode = (g_gfx[5] & 0x08) != 0 ? 1 : 0;
    g_pc.compare = g_gfx[2];
    g_pc.dont_care = g_gfx[7];
    g_pc.read_plane = (uint8_t)(g_gfx[4] & 3);
    g_pc.fast_direct = (g_pc.map_mask == 0x0F && g_pc.wmode == 0 &&
                        g_pc.rotate == 0 && g_pc.alu == 0 &&
                        g_pc.enable_sr == 0 && g_pc.bit_mask == 0xFF &&
                        !g_pc.odd_even) ? 1 : 0;
}

#define TEXT_MAX_COLS 80
#define TEXT_MAX_ROWS 50
#define TEXT_ROW_BYTES ((TEXT_MAX_ROWS + 7) / 8)

// Write-driven text row bitmap. A guest write into the text page marks only the
// row it lands in, so a normal screen update rebuilds one or two panel rows
// instead of all 240. Rows that hold blinking attributes are remembered so a
// blink phase change repaints exactly those, plus the cursor row.
static uint8_t g_text_dirty[TEXT_ROW_BYTES];
static uint8_t g_text_blink[TEXT_ROW_BYTES];
static int g_text_dirty_all = 1;
static int g_last_blink = -1;

static inline void text_bit_set(uint8_t *bm, int row)
{
    if ((unsigned)row < TEXT_MAX_ROWS)
        bm[row >> 3] |= (uint8_t)(1u << (row & 7));
}

static inline int text_bit_get(const uint8_t *bm, int row)
{
    return ((unsigned)row < TEXT_MAX_ROWS) &&
           ((bm[row >> 3] >> (row & 7)) & 1u);
}

static void text_touch_all(void)
{
    memset(g_text_dirty, 0xFF, sizeof(g_text_dirty));
    g_text_dirty_all = 1;
}

static void recalc_view(void);
static uint8_t read_pixel(int x, int y);
static int g_panel_force;
// Per-panel-row repaint requests (bit y = row y), used by the live OSD.
static uint32_t g_panel_rows[8];
static inline int panel_row_test(int y)
{
    return (int)((g_panel_rows[y >> 5] >> (y & 31)) & 1u);
}
static inline void panel_row_set(int y)
{
    if (y >= 0 && y < LCD_PANEL_H)
        g_panel_rows[y >> 5] |= 1u << (y & 31);
}
static inline int panel_rows_any(void)
{
    for (int i = 0; i < 8; i++)
        if (g_panel_rows[i])
            return 1;
    return 0;
}
static void panel_rows_clear(void)
{
    memset(g_panel_rows, 0, sizeof(g_panel_rows));
}

static int g_mouse_visible, g_mouse_x, g_mouse_y, g_mouse_buttons;
static int g_mouse_last_x = -1, g_mouse_last_y = -1;

static uint32_t g_last_render_ms;
static uint32_t g_last_seq;

// ---------------------------------------------------------------------------
// V6: write-driven source-line dirty bitmap. Written by the CPU memory paths,
// consumed by render_graphics_frame(). When the guest rewrites most of the
// screen the adaptive governor turns tracking off and falls back to the old
// full-frame behaviour, so full-screen games never pay the tracking cost.
// ---------------------------------------------------------------------------
#define GFX_MAX_ROWS 480
static uint8_t g_row_dirty[(GFX_MAX_ROWS + 7) / 8];
static int g_row_dirty_any;
volatile int g_video_row_mode = 1;
uint32_t g_video_write_bytes;
static int g_gfx_full_streak, g_gfx_sparse_streak;



static inline int gfx_row_of(uint32_t addr)
{
    switch (g_type) {
    case VT_PLANAR: {
        if (addr < 0xA0000u || addr >= 0xB0000u)
            return -1;
        int bpr = (g_src_w + 7) >> 3;
        if (bpr <= 0)
            return -1;
        if (bpr != g_planar_bpr) {
            g_planar_bpr = bpr;
            g_planar_magic = 0xFFFFFFFFu / (uint32_t)bpr + 1u;
            g_last_row = -1;
        }
        uint32_t o = addr - 0xA0000u;
        if (g_last_row >= 0 && (uint32_t)g_last_row < (uint32_t)g_src_h) {
            uint32_t base = (uint32_t)g_last_row * (uint32_t)bpr;
            if (o >= base && o - base < (uint32_t)bpr)
                return g_last_row;
        }
        int y = (int)(((uint64_t)o * g_planar_magic) >> 32);
        if (y < g_src_h) {
            g_last_row = y;
            return y;
        }
        return -1;
    }
    case VT_VGA256: {
        if (addr < 0xA0000u)
            return -1;
        uint32_t o = addr - 0xA0000u;
        if (o >= 320u * (uint32_t)g_src_h)
            return -1;
        return (int)(o / 320u);
    }
    case VT_MCGA1: {
        if (addr < 0xA0000u)
            return -1;
        uint32_t o = addr - 0xA0000u;
        if (o >= 80u * (uint32_t)g_src_h)
            return -1;
        return (int)(o / 80u);
    }
    case VT_CGA1:
    case VT_CGA2: {
        if (addr < 0xB8000u || addr >= 0xBC000u)
            return -1;
        uint32_t off = addr - 0xB8000u;
        uint32_t bank = off >> 13;
        uint32_t inner = off & 0x1FFFu;
        int y = (int)((inner / 80u) * 2u + bank);
        return (y < g_src_h) ? y : -1;
    }
    case VT_HGC: {
        if (addr < 0xB0000u || addr >= 0xB8000u)
            return -1;
        uint32_t off = addr - 0xB0000u;
        uint32_t bank = off >> 13;
        uint32_t inner = off & 0x1FFFu;
        int y = (int)((inner / 90u) * 4u + bank);
        return (y < g_src_h) ? y : -1;
    }
    default:
        return -1;
    }
}

static inline void gfx_row_set(int y)
{
    if ((unsigned)y < (unsigned)g_src_h && y < GFX_MAX_ROWS) {
        g_row_dirty[y >> 3] |= (uint8_t)(1u << (y & 7));
        g_row_dirty_any = 1;
    }
}

static inline int gfx_row_test(int y)
{
    return (g_row_dirty[y >> 3] >> (y & 7)) & 1;
}

static inline void gfx_row_clear(int y)
{
    g_row_dirty[y >> 3] &= (uint8_t)~(1u << (y & 7));
}

static void gfx_mark_all(void)
{
    int bytes = (g_src_h + 7) / 8;
    if (bytes > (int)sizeof(g_row_dirty))
        bytes = (int)sizeof(g_row_dirty);
    for (int i = 0; i < bytes; i++) {
        int base = i * 8;
        uint8_t m = 0xFF;
        if (base + 8 > g_src_h)
            m = (uint8_t)((1u << (g_src_h - base)) - 1u);
        g_row_dirty[i] |= m;
    }
    g_row_dirty_any = 1;
}


// ---------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------
static uint32_t video_us(void)
{
    static int dwt_ok = -1;
    static uint32_t cycles_per_us = 1;
    if (__builtin_expect(dwt_ok < 0, 0)) {
        DEMCR |= CoreDebug_DEMCR_TRCENA;
        DWT_CYCCNT = 0;
        DWT_CTRL |= 1u;
        dwt_ok = (DWT_CTRL & 1u) ? 1 : 0;
        uint32_t c = board_sysclk_hz() / 1000000u;
        cycles_per_us = c ? c : 1u;
    }
    if (dwt_ok)
        return DWT_CYCCNT / cycles_per_us;
    return millis() * 1000u;
}

static inline int clamp_int(int v, int lo, int hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static inline uint8_t *vram_ptr(void)
{
    return mem_ptr(g_vram_base);
}

static uint32_t vram_start_bytes(void)
{
    return (((uint32_t)g_crtc[0x0C] << 8) | g_crtc[0x0D]) * 2u;
}

static inline uint8_t *plane_ptr(int p, uint32_t off)
{
    uint32_t o = off & 0xFFFFu;
    uint32_t addr = 0xA0000u + (uint32_t)p * 0x10000u + o;
    if (addr >= 0xB8000u && addr < 0xC0000u)
        return g_video_block + (addr - 0xB8000u);
    return g_ext_sram + addr;
}

// Plane-specific pointers without the runtime p*64K arithmetic in plane_ptr.
static inline uint8_t *plane_p0(uint32_t o)
{
    return g_ext_sram + 0xA0000u + o;
}

static inline uint8_t *plane_p1(uint32_t o)
{
    return (o < 0x8000u) ? g_ext_sram + 0xB0000u + o
                         : g_video_block + (o - 0x8000u);
}

// Byte access for plane 1 when a scanline straddles the 0x8000 split between
// external SRAM and the CCM video block.
static inline uint8_t plane1_byte(uint32_t o)
{
    return (o < 0x8000u) ? g_ext_sram[0xB0000u + o] : g_video_block[o - 0x8000u];
}

static inline uint8_t *plane_p2(uint32_t o)
{
    return g_ext_sram + 0xC0000u + o;
}

static inline uint8_t *plane_p3(uint32_t o)
{
    return g_ext_sram + 0xD0000u + o;
}

static inline int is_mono_planar(void)
{
    return g_type == VT_PLANAR && (g_mode == 0x0F || g_mode == 0x11);
}

// Called for every video-window write while line tracking is enabled.
void emu_video_note_write(unsigned int addr)
{
    if (g_type == VT_TEXT) {
        // Text page write: mark the row it lands in. The CRTC start address
        // shifts what is displayed, so subtract it before mapping to the
        // visible row; otherwise scrolled pages mark the wrong row.
        unsigned int per_row = (unsigned int)g_cols * 2u;
        uint32_t start = vram_start_bytes();
        uint32_t off = addr - g_vram_base;
        uint32_t span = per_row * (uint32_t)g_rows;
        if (!per_row) {
            text_touch_all();
            return;
        }
        if (off < start || off - start >= span)
            return;                     // not part of the displayed page
        text_bit_set(g_text_dirty, (int)((off - start) / per_row));
        return;
    }
    if (!g_video_row_mode) {
        g_gfx_dirty = 1;
        return;
    }
    int y = gfx_row_of(addr);
    if (y >= 0)
        gfx_row_set(y);
    else
        g_gfx_dirty = 1;
}

// Range variant for bulk writers (REP / mem_block_write). Over-marking rows is
// safe: the bitmap only says "this line may have changed".
void emu_video_note_write_range(unsigned int addr, unsigned int len)
{
    if (!len)
        return;
    if (g_type == VT_TEXT) {
        unsigned int per_row = (unsigned int)g_cols * 2u;
        uint32_t start = vram_start_bytes();
        uint32_t off = addr - g_vram_base;
        uint32_t span = per_row * (uint32_t)g_rows;
        if (!per_row) {
            text_touch_all();
            return;
        }
        uint32_t end = off + len;
        uint32_t vis0 = start;
        uint32_t vis1 = start + span;
        if (end <= vis0 || off >= vis1)
            return;                     // entirely outside the visible page
        uint32_t a = (off > vis0 ? off : vis0) - start;
        uint32_t b = (end < vis1 ? end : vis1) - start;
        int r0 = (int)(a / per_row);
        int r1 = (int)((b - 1u) / per_row);
        for (int r = r0; r <= r1; r++)
            text_bit_set(g_text_dirty, r);
        return;
    }
    if (!g_video_row_mode) {
        g_gfx_dirty = 1;
        return;
    }
    int y0 = gfx_row_of(addr);
    int y1 = gfx_row_of(addr + len - 1u);
    if (y0 < 0 || y1 < 0) {
        g_gfx_dirty = 1;
        return;
    }
    if (y0 > y1) {
        int t = y0;
        y0 = y1;
        y1 = t;
    }
    for (int y = y0; y <= y1; y++)
        gfx_row_set(y);
}

static inline uint8_t planar_result(const planar_cfg_t *c, int p,
                                    uint8_t value, uint8_t rotated)
{
    uint8_t l = g_latch[p];
    if (c->wmode == 1)
        return l;
    if (c->wmode == 3) {
        uint8_t sel = (uint8_t)(rotated & c->bit_mask);
        uint8_t src = (c->set_reset & (1 << p)) ? 0xFF : 0x00;
        switch (c->alu) {
        case 1: src = (uint8_t)(src & l); break;
        case 2: src = (uint8_t)(src | l); break;
        case 3: src = (uint8_t)(src ^ l); break;
        default: break;
        }
        return (uint8_t)((l & (uint8_t)~sel) | (src & sel));
    }
    uint8_t src;
    if (c->wmode == 2)
        src = (value & (1 << p)) ? 0xFF : 0x00;
    else if (c->enable_sr & (1 << p))
        src = (c->set_reset & (1 << p)) ? 0xFF : 0x00;
    else
        src = rotated;
    switch (c->alu) {
    case 1: src = (uint8_t)(src & l); break;
    case 2: src = (uint8_t)(src | l); break;
    case 3: src = (uint8_t)(src ^ l); break;
    default: break;
    }
    return (uint8_t)((l & (uint8_t)~c->bit_mask) | (src & c->bit_mask));
}

// Write one planar byte (no byte count / dirty bookkeeping). All four plane
// results are computed in parallel in one 32-bit word; each byte is
// independent, so the same ALU/mask step covers planes 0..3 at once.
static inline void planar_write_byte(uint32_t o, uint8_t value)
{
    const planar_cfg_t *c = &g_pc;
    if (c->fast_direct) {
        *plane_p0(o) = value;
        *plane_p1(o) = value;
        *plane_p2(o) = value;
        *plane_p3(o) = value;
        return;
    }
    if (c->wmode == 1) {
        if (c->map_mask == 0x0F && !c->odd_even) {
            *plane_p0(o) = g_latch[0];
            *plane_p1(o) = g_latch[1];
            *plane_p2(o) = g_latch[2];
            *plane_p3(o) = g_latch[3];
        } else {
            for (int p = 0; p < 4; p++) {
                if (!(c->map_mask & (1u << p)))
                    continue;
                if (c->odd_even && ((p & 1) != (int)(o & 1)))
                    continue;
                *plane_ptr(p, o) = g_latch[p];
            }
        }
        return;
    }
    uint8_t rotated = value;
    if (c->rotate && (c->wmode == 0 || c->wmode == 3))
        rotated = (uint8_t)((value >> c->rotate) |
                            (uint8_t)(value << (8 - c->rotate)));
    uint32_t l = (uint32_t)g_latch[0] |
                 ((uint32_t)g_latch[1] << 8) |
                 ((uint32_t)g_latch[2] << 16) |
                 ((uint32_t)g_latch[3] << 24);
    uint32_t src;
    if (c->wmode == 3) {
        src = 0;
        for (int p = 0; p < 4; p++) {
            if (c->set_reset & (1u << p))
                src |= 0xFFu << (8 * p);
        }
    } else if (c->wmode == 2) {
        src = (value & 1u) ? 0x000000FFu : 0u;
        if (value & 2u) src |= 0x0000FF00u;
        if (value & 4u) src |= 0x00FF0000u;
        if (value & 8u) src |= 0xFF000000u;
    } else if (c->enable_sr == 0) {
        src = (uint32_t)rotated * 0x01010101u;
    } else {
        src = 0;
        for (int p = 0; p < 4; p++) {
            uint8_t s;
            if (c->enable_sr & (1u << p))
                s = (c->set_reset & (1u << p)) ? 0xFF : 0x00;
            else
                s = rotated;
            src |= (uint32_t)s << (8 * p);
        }
    }
    switch (c->alu) {
    case 1: src &= l; break;
    case 2: src |= l; break;
    case 3: src ^= l; break;
    default: break;
    }
    uint32_t res;
    if (c->wmode == 3) {
        uint32_t sel = (uint32_t)(rotated & c->bit_mask);
        uint32_t sel4 = sel * 0x01010101u;
        res = (l & ~sel4) | (src & sel4);
    } else {
        uint32_t bm = (uint32_t)c->bit_mask * 0x01010101u;
        res = (l & ~bm) | (src & bm);
    }
    if (!c->odd_even && c->map_mask == 0x0F) {
        *plane_p0(o) = (uint8_t)res;
        *plane_p1(o) = (uint8_t)(res >> 8);
        *plane_p2(o) = (uint8_t)(res >> 16);
        *plane_p3(o) = (uint8_t)(res >> 24);
    } else {
        for (int p = 0; p < 4; p++) {
            if (!(c->map_mask & (1u << p)))
                continue;
            if (c->odd_even && ((p & 1) != (int)(o & 1)))
                continue;
            *plane_ptr(p, o) = (uint8_t)(res >> (8 * p));
        }
    }
}

static inline void planar_note_range(unsigned int addr, unsigned int span)
{
    g_video_write_bytes += span;
    if (g_video_row_mode) {
        int y0 = gfx_row_of(addr);
        int y1 = gfx_row_of(addr + span - 1u);
        if (y0 >= 0 && y1 >= 0) {
            if (y0 > y1) {
                int t = y0;
                y0 = y1;
                y1 = t;
            }
            for (int y = y0; y <= y1; y++)
                gfx_row_set(y);
        } else {
            g_gfx_dirty = 1;
        }
    } else {
        g_gfx_dirty = 1;
    }
    g_video_write_seq++;
}

// REP STOS to planar VRAM: latch/ALU/bit-mask results are constant for the
// repeated value, so precompute the four plane bytes once and then just store
// them. Returns 1 when handled (all write modes).
int emu_video_rep_stos(unsigned int addr, unsigned char lo, unsigned char hi,
                       unsigned int count, unsigned int step)
{
    if (g_type != VT_PLANAR || is_mono_planar())
        return 0;
    if (addr < 0xA0000u || count == 0)
        return 0;
    unsigned int span = count * step;
    if (span > 0xB0000u - addr)
        return 0;
    const planar_cfg_t *c = &g_pc;
    uint8_t rot_lo = lo, rot_hi = hi;
    if (c->rotate && (c->wmode == 0 || c->wmode == 3)) {
        rot_lo = (uint8_t)((lo >> c->rotate) | (uint8_t)(lo << (8 - c->rotate)));
        rot_hi = (uint8_t)((hi >> c->rotate) | (uint8_t)(hi << (8 - c->rotate)));
    }
    uint8_t res_lo[4], res_hi[4];
    for (int p = 0; p < 4; p++) {
        res_lo[p] = planar_result(c, p, lo, rot_lo);
        res_hi[p] = planar_result(c, p, hi, rot_hi);
    }
    uint32_t base = addr - 0xA0000u;
    if (c->fast_direct) {
        uint32_t end = base + span;
        for (uint32_t o = base; o < end;) {
            uint32_t lim = (o < 0x8000u) ? 0x8000u : 0x10000u;
            uint32_t chunk = (end < lim ? end : lim) - o;
            uint8_t *p0 = g_ext_sram + 0xA0000u + o;
            uint8_t *p1 = (o >= 0x8000u)
                        ? g_video_block + (o - 0x8000u)
                        : g_ext_sram + 0xB0000u + o;
            uint8_t *p2 = g_ext_sram + 0xC0000u + o;
            uint8_t *p3 = g_ext_sram + 0xD0000u + o;
            if (step == 1) {
                for (uint32_t k = 0; k < chunk; k++) {
                    p0[k] = lo;
                    p1[k] = lo;
                    p2[k] = lo;
                    p3[k] = lo;
                }
            } else {
                uint32_t phase = (o - base) & 1u;
                for (uint32_t k = 0; k < chunk; k++) {
                    uint8_t v = ((phase + k) & 1u) ? hi : lo;
                    p0[k] = v;
                    p1[k] = v;
                    p2[k] = v;
                    p3[k] = v;
                }
            }
            o += chunk;
        }
    } else if (!c->odd_even && c->map_mask == 0x0F) {
        // Constant per-plane results: write whole contiguous chunks and split
        // only where plane 1 crosses into the CCM video block.
        uint32_t end = base + span;
        for (uint32_t o = base; o < end;) {
            uint32_t lim = (o < 0x8000u) ? 0x8000u : 0x10000u;
            uint32_t chunk = (end < lim ? end : lim) - o;
            uint8_t *p0 = plane_p0(o);
            uint8_t *p1 = plane_p1(o);
            uint8_t *p2 = plane_p2(o);
            uint8_t *p3 = plane_p3(o);
            if (step == 1) {
                for (uint32_t k = 0; k < chunk; k++) {
                    p0[k] = res_lo[0];
                    p1[k] = res_lo[1];
                    p2[k] = res_lo[2];
                    p3[k] = res_lo[3];
                }
            } else {
                uint32_t phase = (o - base) & 1u;
                for (uint32_t k = 0; k < chunk; k++) {
                    const uint8_t *r = ((phase + k) & 1u) ? res_hi : res_lo;
                    p0[k] = r[0];
                    p1[k] = r[1];
                    p2[k] = r[2];
                    p3[k] = r[3];
                }
            }
            o += chunk;
        }
    } else {
        for (unsigned int i = 0; i < count; i++) {
            uint32_t o = base + i * step;
            for (int p = 0; p < 4; p++) {
                if (!(c->map_mask & (1u << p)))
                    continue;
                if (c->odd_even && ((p & 1) != (int)(o & 1)))
                    continue;
                *plane_ptr(p, o) = res_lo[p];
            }
            if (step == 2) {
                uint32_t o2 = o + 1;
                for (int p = 0; p < 4; p++) {
                    if (!(c->map_mask & (1u << p)))
                        continue;
                    if (c->odd_even && ((p & 1) != (int)(o2 & 1)))
                        continue;
                    *plane_ptr(p, o2) = res_hi[p];
                }
            }
        }
    }
    planar_note_range(addr, span);
    return 1;
}

// REP MOVS to planar VRAM from a linear source buffer. Per-byte semantics are
// identical to emu_video_write8, but there is no CPU decode/MODRM/read hook and
// only one dirty-range update for the whole run.
int emu_video_rep_movs(unsigned int dst_addr, const unsigned char *src,
                       unsigned int count, unsigned int step)
{
    if (g_type != VT_PLANAR || is_mono_planar())
        return 0;
    if (!src || count == 0 || dst_addr < 0xA0000u)
        return 0;
    unsigned int span = count * step;
    if (span > 0xB0000u - dst_addr)
        return 0;
    uint32_t base = dst_addr - 0xA0000u;
    if (g_pc.fast_direct) {
        uint32_t end = base + span;
        for (uint32_t o = base; o < end;) {
            uint32_t lim = (o < 0x8000u) ? 0x8000u : 0x10000u;
            uint32_t chunk = (end < lim ? end : lim) - o;
            uint8_t *p0 = g_ext_sram + 0xA0000u + o;
            uint8_t *p1 = (o >= 0x8000u)
                        ? g_video_block + (o - 0x8000u)
                        : g_ext_sram + 0xB0000u + o;
            uint8_t *p2 = g_ext_sram + 0xC0000u + o;
            uint8_t *p3 = g_ext_sram + 0xD0000u + o;
            const uint8_t *sp = src + (o - base);
            for (uint32_t k = 0; k < chunk; k++) {
                uint8_t v = sp[k];
                p0[k] = v;
                p1[k] = v;
                p2[k] = v;
                p3[k] = v;
            }
            o += chunk;
        }
    } else {
        uint32_t o = base;
        for (unsigned int i = 0; i < count; i++) {
            planar_write_byte(o, src[0]);
            if (step == 2)
                planar_write_byte(o + 1, src[1]);
            o += step;
            src += step;
        }
    }
    planar_note_range(dst_addr, span);
    return 1;
}

static inline uint16_t dac_color565(int idx)
{
    const uint8_t *c = g_dac[idx & 0xFF];
    return (uint16_t)((((c[0] & 0x3F) >> 1) << 11) |
                      ((c[1] & 0x3F) << 5) |
                      ((c[2] & 0x3F) >> 1));
}

static inline uint16_t cga_color565(int idx)
{
    return g_cga16[idx & 15];
}

static void init_dac_ega(void)
{
    for (int i = 0; i < 64; i++) {
        g_dac[i][0] = (uint8_t)(((i & 0x20) ? 0x15 : 0) + ((i & 0x04) ? 0x2A : 0));
        g_dac[i][1] = (uint8_t)(((i & 0x10) ? 0x15 : 0) + ((i & 0x02) ? 0x2A : 0));
        g_dac[i][2] = (uint8_t)(((i & 0x08) ? 0x15 : 0) + ((i & 0x01) ? 0x2A : 0));
    }
    for (int i = 64; i < 256; i++)
        g_dac[i][0] = g_dac[i][1] = g_dac[i][2] = 0;
    g_dac565_valid = 0;
}

static void init_dac_vga256(void)
{
    for (int i = 0; i < 16; i++) {
        uint16_t c = g_cga16[i];
        // RGB565 -> 6-bit DAC components.
        g_dac[i][0] = (uint8_t)((((c >> 11) & 0x1F) * 63 + 15) / 31);
        g_dac[i][1] = (uint8_t)(((c >> 5) & 0x3F));
        g_dac[i][2] = (uint8_t)(((c & 0x1F) * 63 + 15) / 31);
    }
    for (int i = 16; i < 32; i++) {
        uint8_t v = (uint8_t)((i - 16) * 63 / 15);
        g_dac[i][0] = g_dac[i][1] = g_dac[i][2] = v;
    }
    for (int i = 32; i < 256; i++) {
        int h = i - 32;
        g_dac[i][0] = (uint8_t)((h * 7) & 63);
        g_dac[i][1] = (uint8_t)((h * 13) & 63);
        g_dac[i][2] = (uint8_t)((h * 29) & 63);
    }
    g_dac565_valid = 0;
}

static void attr_default_palette(void)
{
    static const uint8_t pal[16] = {
        0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x14, 0x07,
        0x38, 0x39, 0x3A, 0x3B, 0x3C, 0x3D, 0x3E, 0x3F
    };
    for (int i = 0; i < 16; i++)
        g_attr[i] = pal[i];
}

// ---------------------------------------------------------------------------
// Mode table
// ---------------------------------------------------------------------------
static int resolve_adapter(int mode)
{
    if (g_adapter_cfg != EMU_ADAPTER_AUTO)
        return g_adapter_cfg;
    if (mode == 7)
        return EMU_ADAPTER_MDA;
    if (mode >= 0x0D && mode <= 0x10)
        return EMU_ADAPTER_EGA;
    if (mode >= 0x11 && mode <= 0x13)
        return EMU_ADAPTER_VGA;
    return EMU_ADAPTER_CGA;
}

static void set_geometry(int cols, int rows, const font_t *font,
                         int cell_w, int cell_h, int scale_x, int scale_y,
                         uint32_t vram, uint32_t page_size)
{
    g_cols = cols;
    g_rows = rows;
    g_font = font;
    g_cell_w = cell_w;
    g_cell_h = cell_h;
    g_scale_x = scale_x;
    g_scale_y = scale_y;
    g_src_w = cols * cell_w;
    g_src_h = rows * cell_h;
    g_vram_base = vram;
    g_page_size = page_size;
    // recalc_view() derives the divisor and the panel-space origin from the new
    // source geometry: centred when the picture is smaller than the panel,
    // clipped from the top-left when it is larger.
    recalc_view();
}

static void clear_text_vram(uint8_t attr)
{
    uint8_t *base = vram_ptr();
    int cells = g_cols * g_rows;
    for (int i = 0; i < cells; i++) {
        base[i * 2] = ' ';
        base[i * 2 + 1] = attr;
    }
}

static void clear_graphics_vram(void)
{
    if (g_type == VT_CGA2 || g_type == VT_CGA1)
        memset(mem_ptr(0xB8000), 0, 0x4000);
    else if (g_type == VT_HGC)
        memset(mem_ptr(0xB0000), 0, 0x8000);
    else if (g_type == VT_VGA256)
        memset(mem_ptr(0xA0000), 0, 64000);
    else if (g_type == VT_MCGA1)
        memset(mem_ptr(0xA0000), 0, 38400);
    else if (g_type == VT_PLANAR) {
        if (is_mono_planar()) {
            // The 0x10000-byte mono bitmap also crosses page 23 (CCM text
            // block) at B8000; clear page by page so the upper part of the
            // bitmap is really cleared instead of hitting unused SRAM.
            uint32_t off = 0;
            while (off < 0x10000u) {
                uint32_t phys = 0xA0000u + off;
                uint32_t chunk = 0x8000u - (phys & 0x7FFFu);
                if (chunk > 0x10000u - off)
                    chunk = 0x10000u - off;
                memset(mem_ptr(0xA0000u + off), 0, chunk);
                off += chunk;
            }
        } else {
            // Each plane is a full 64 KB, but the backing store is split into
            // 32 KB pages and plane 1 crosses from external SRAM into the CCM
            // text block at B8000. Clear one physical page at a time.
            for (int p = 0; p < 4; p++) {
                uint32_t off = 0;
                while (off < PLANE_SIZE) {
                    uint32_t phys = 0xA0000u + (uint32_t)p * PLANE_STRIDE + off;
                    uint32_t chunk = 0x8000u - (phys & 0x7FFFu);
                    if (chunk > PLANE_SIZE - off)
                        chunk = PLANE_SIZE - off;
                    memset(plane_ptr(p, off), 0, chunk);
                    off += chunk;
                }
            }
        }
    }
}

static void update_bda_geometry(void)
{
    mem_write8(0x449, (unsigned char)g_mode);
    mem_write16(0x44A, (unsigned short)g_cols);
    mem_write16(0x44C, (unsigned short)g_page_size);
    mem_write8(0x450, 0);
    mem_write8(0x451, 0);
    mem_write8(0x462, 0);
    mem_write8(0x484, (unsigned char)(g_rows - 1));
    mem_write8(0x485, (unsigned char)g_font->h);
    if (g_type == VT_TEXT) {
        mem_write8(0x460, (unsigned char)(g_font->h - 1));
        mem_write8(0x461, (unsigned char)(g_font->h > 1 ? g_font->h - 2 : 0));
    }
    unsigned int font_off = 0xF000;
    if (g_mode == 0x0F || g_mode == 0x10 || g_mode == 7)
        font_off = 0xD000;
    else if (g_mode == 0x11 || g_mode == 0x12)
        font_off = 0xE000;
    else if ((g_mode == 2 || g_mode == 3) && g_font->h >= 16)
        font_off = 0xE000;
    else if ((g_mode == 2 || g_mode == 3) && g_font->h >= 14)
        font_off = 0xD000;
    mem_write16(0x10C, (unsigned short)font_off);
    mem_write16(0x10E, 0xF000);
}

// Lite: the divisor and viewport come from the zoom setting (fit / 1:1 /
// 1:2 / 1:4); the panel is always smaller than the emulated picture.
static void apply_scaling(void)
{
    recalc_view();
}

static void apply_mode_ex(int mode, int update_bda, int clear_vram)
{
    if (mode != 0x43 && mode != 0x50 && mode > 0x13)
        mode = 3;

    g_mode = mode;
    g_active_adapter = resolve_adapter(mode);
    g_type = VT_TEXT;
    g_cga_pal = g_cga_int = g_cga_bg = 0;
    g_blink_enabled = 1;
    g_attr_flipflop = 0;
    g_hgc_graphics = 0;
    memset(g_latch, 0, sizeof(g_latch));

    if (mode == 0 || mode == 1) {
        set_geometry(40, 25, &F_CGA8, 16, 16, 2, 2, 0xB8000, 0x1000);
    } else if (mode == 2 || mode == 3) {
        if (g_active_adapter == EMU_ADAPTER_MDA || g_active_adapter == EMU_ADAPTER_HGC)
            set_geometry(80, 25, &F_MDA9, 9, 14, 1, 1, 0xB0000, 0x1000);
        else if (g_active_adapter == EMU_ADAPTER_VGA ||
                 g_active_adapter == EMU_ADAPTER_MCGA)
            set_geometry(80, 25, &F_VGA9, 9, 16, 1, 1, 0xB8000, 0x1000);
        else if (g_active_adapter == EMU_ADAPTER_EGA)
            set_geometry(80, 25, &F_EGA8, 8, 14, 1, 1, 0xB8000, 0x1000);
        else
            set_geometry(80, 25, &F_CGA8, 8, 16, 1, 2, 0xB8000, 0x1000);
    } else if (mode == 7) {
        if (g_active_adapter == EMU_ADAPTER_VGA || g_active_adapter == EMU_ADAPTER_MCGA)
            set_geometry(80, 25, &F_VGA9, 9, 16, 1, 1, 0xB8000, 0x1000);
        else if (g_active_adapter == EMU_ADAPTER_EGA)
            set_geometry(80, 25, &F_EGA8, 8, 14, 1, 1, 0xB8000, 0x1000);
        else if (g_active_adapter == EMU_ADAPTER_CGA)
            set_geometry(80, 25, &F_CGA8, 8, 16, 1, 2, 0xB8000, 0x1000);
        else
            set_geometry(80, 25, &F_MDA9, 9, 14, 1, 1, 0xB0000, 0x1000);
    } else if (mode == 4 || mode == 5) {
        g_type = VT_CGA2;
        g_cols = 40; g_rows = 25; g_font = &F_CGA8;
        g_cell_w = 8; g_cell_h = 8;
        g_src_w = 320; g_src_h = 200;
        g_vram_base = 0xB8000; g_page_size = 0x4000;
    } else if (mode == 6) {
        g_type = VT_CGA1;
        g_cols = 80; g_rows = 25; g_font = &F_CGA8;
        g_cell_w = 8; g_cell_h = 8;
        g_src_w = 640; g_src_h = 200;
        g_vram_base = 0xB8000; g_page_size = 0x4000;
    } else if (mode == 0x43) {
        set_geometry(80, 43, &F_CGA8, 8, 8, 1, 1, 0xB8000, 0x2000);
    } else if (mode == 0x50) {
        set_geometry(80, 50, &F_CGA8, 8, 8, 1, 1, 0xB8000, 0x2000);
    } else if (mode == 0x0D) {
        g_type = VT_PLANAR;
        g_cols = 40; g_rows = 25; g_font = &F_CGA8;
        g_cell_w = 8; g_cell_h = 8;
        g_src_w = 320; g_src_h = 200;
        g_vram_base = 0xA0000; g_page_size = 0x10000;
    } else if (mode == 0x0E) {
        g_type = VT_PLANAR;
        g_cols = 80; g_rows = 25; g_font = &F_CGA8;
        g_cell_w = 8; g_cell_h = 8;
        g_src_w = 640; g_src_h = 200;
        g_vram_base = 0xA0000; g_page_size = 0x10000;
    } else if (mode == 0x0F || mode == 0x10) {
        g_type = VT_PLANAR;
        g_cols = 80; g_rows = 25; g_font = &F_EGA8;
        g_cell_w = 8; g_cell_h = 14;
        g_src_w = 640; g_src_h = 350;
        g_vram_base = 0xA0000; g_page_size = 0x10000;
    } else if (mode == 0x11) {
        g_type = (g_active_adapter == EMU_ADAPTER_MCGA) ? VT_MCGA1 : VT_PLANAR;
        g_cols = 80; g_rows = 30; g_font = &F_VGA8;
        g_cell_w = 8; g_cell_h = 16;
        g_src_w = 640; g_src_h = 480;
        g_vram_base = 0xA0000; g_page_size = 0x10000;
    } else if (mode == 0x12) {
        g_type = VT_PLANAR;
        g_cols = 80; g_rows = 30; g_font = &F_VGA8;
        g_cell_w = 8; g_cell_h = 16;
        g_src_w = 640; g_src_h = 480;
        g_vram_base = 0xA0000; g_page_size = 0x10000;
    } else if (mode == 0x13) {
        g_type = VT_VGA256;
        g_cols = 40; g_rows = 25; g_font = &F_CGA8;
        g_cell_w = 8; g_cell_h = 8;
        g_src_w = 320; g_src_h = 200;
        g_vram_base = 0xA0000; g_page_size = 0x10000;
    }

    apply_scaling();

    if (g_type == VT_PLANAR) {
        memset(g_seq, 0, sizeof(g_seq));
        memset(g_gfx, 0, sizeof(g_gfx));
        memset(g_attr, 0, sizeof(g_attr));
        attr_default_palette();
        g_seq[2] = 0x0F;
        g_seq[4] = 0x06;
        g_gfx[8] = 0xFF;
        planar_cfg_update();
    }

    if (g_type == VT_VGA256)
        init_dac_vga256();
    else
        init_dac_ega();

    if (clear_vram) {
        if (g_type == VT_TEXT)
            clear_text_vram(0x07);
        else
            clear_graphics_vram();
    }

    if (update_bda)
        update_bda_geometry();

    // Row bitmaps are meaningless after a mode change: repaint everything.
    text_touch_all();
    memset(g_text_blink, 0, sizeof(g_text_blink));
    g_last_blink = -1;
    g_mode_dirty = 1;
    g_gfx_dirty = 1;
    g_video_write_bytes = 0;
    memset(g_row_dirty, 0, sizeof(g_row_dirty));
    g_row_dirty_any = 0;
    g_repair_done = 0;
    g_last_gfx_ms = millis();
    g_gfx_full_streak = 0;
    g_gfx_sparse_streak = 0;
    emu_term_reset();

    text_touch_all();
    g_panel_force = 1;
}

static void apply_mode(int mode)
{
    apply_mode_ex(mode, 1, 1);
}

void emu_video_restore(void)
{
    // BDA/VRAM were restored from the snapshot; rebuild the renderer state
    // without touching either.
    apply_mode_ex(mem_read8(0x449), 0, 0);
    text_touch_all();
    memset(g_text_blink, 0, sizeof(g_text_blink));
    g_last_blink = -1;
    g_gfx_dirty = 1;
}

void emu_video_set_adapter(int adapter)
{
    g_adapter_cfg = clamp_int(adapter, 0, 6);
    apply_mode(g_mode);
}

int emu_video_adapter(void)
{
    return g_adapter_cfg;
}

void emu_video_set_mode(int mode)
{
    apply_mode(mode);
}

// ---------------------------------------------------------------------------
// Text rendering
// ---------------------------------------------------------------------------
static uint8_t *text_base(void)
{
    int page = mem_read8(0x462) & 7;
    uint32_t start = (((uint32_t)g_crtc[0x0C] << 8) | g_crtc[0x0D]) * 2u;
    return mem_ptr(g_vram_base + (uint32_t)page * g_page_size + start);
}

// ---------------------------------------------------------------------------
// Lite presentation: sample the guest video straight into the 320x240 panel
// ---------------------------------------------------------------------------
// The adapters produce 320x200 .. 720x400 while the ILI9341 panel is 320x240,
// so each panel pixel samples the guest VRAM at
//     (view_x + px * div, view_y + py * div)
// where div comes from the zoom setting (fit / 1:1 / 1:2 / 1:4). Only dirty
// rows are rebuilt, and each one is queued to DMA2 (double-buffered line
// buffer) so the CPU builds the next row while the panel still receives this
// one. Rows outside the guest picture carry the info strip drawn by emu_osd.c.
#define PANEL_MAX_W 320
#define PANEL_MAX_H 320

static int g_pw = LCD_PANEL_W;
static int g_ph = LCD_PANEL_H;

#define SRC_MAX_W 720

static uint16_t g_line[PANEL_MAX_W] __attribute__((aligned(4)));
// Second line buffer for the panel DMA pipeline: present_frame builds into one
// while DMA2 streams the other to the ILI9341. Both live in .bss (SRAM3);
// DMA cannot reach CCM on the F4.
static uint16_t g_line_b[PANEL_MAX_W] __attribute__((aligned(4)));
static uint16_t *g_line_dst = g_line;
// One source scanline at native resolution, then scaled to the panel. This
// lets FIT use fractional ratios (720x400 -> 320x178) instead of the old
// integer-only magnifier that clipped the bottom of 640x400/720x400 screens.
static uint16_t g_src_line[SRC_MAX_W] __attribute__((aligned(4)));
static uint16_t g_src_line2[SRC_MAX_W] __attribute__((aligned(4)));
static int g_out_w = LCD_PANEL_W;       // scaled picture size in panel pixels
static int g_out_h = LCD_PANEL_H;

static int g_present_hold;      // LCD self-test owns the panel while set
// Panel rows [0, g_present_bottom) are presented. The on-screen keyboard
// lowers this to its top edge so it can sit on top of a live guest picture.
static int g_present_bottom = LCD_PANEL_H;
static int g_scale_mode = EMU_SCALE_FIT;
static int g_div = 2;
static int g_view_x, g_view_y;      // pan offset in source pixels
static int g_blink_state;
// Set when the OSD speed text changed; the overlay band is rebuilt only then.
static int g_osd_text_dirty;
static uint32_t g_frames;
static uint32_t g_fps, g_fps_frames, g_fps_ms;
static uint32_t g_last_present_ms;
static int g_refresh_fps = 30;              // OSD REFRESH RATE selection
static uint32_t g_frame_interval_ms = 33;   // derived from g_refresh_fps
static uint32_t g_last_present_seq;
// Text-mode cursor bookkeeping: the row the cursor left must be repainted or
// the old block stays on the panel next to the new one.
static int g_last_cursor_row = -1;
// One full repaint is queued after the guest stops writing video memory, so a
// row the incremental tracker missed repairs itself instead of waiting for a
// zoom change.
static uint16_t g_pal_cga4[4];
static uint16_t g_pal16[16];
// 16x16 precomputed horizontal average of the planar palette. Rebuilt only
// when the palette changes; planar_2x_byte then does two lookups per output
// pixel instead of two palette loads plus two avg565 calls.
static uint16_t g_pal16_avg[256];

// Aspect-fit ("contain"): scale the whole picture so it fills as much of the
// panel as possible without cropping. Fractional ratios are allowed, e.g.
// 720x400 -> 320x178, which is what a 80x25 VGA/MDA text screen needs.
static void fit_scale(int *out_w, int *out_h)
{
    long ow = g_src_w;
    long oh = g_src_h;

    if (ow > g_pw || oh > g_ph) {
        // Integer-only aspect comparison: is the source wider than the panel?
        if ((long)g_src_w * g_ph >= (long)g_src_h * g_pw) {
            ow = g_pw;
            oh = ((long)g_src_h * g_pw + g_src_w - 1) / g_src_w;
        } else {
            oh = g_ph;
            ow = ((long)g_src_w * g_ph + g_src_h - 1) / g_src_h;
        }
    }
    if (ow < 1) ow = 1;
    if (oh < 1) oh = 1;
    if (ow > g_pw) ow = g_pw;
    if (oh > g_ph) oh = g_ph;
    *out_w = (int)ow;
    *out_h = (int)oh;
}

// Recompute the scaled picture size and its panel-space origin.
//
// Layout rules:
//   picture larger than the viewport -> top-left aligned, clipped, pannable
//   picture smaller than the viewport -> centred
// The renderer first builds one source scanline at native resolution and then
// scales it horizontally, so fractional ratios work and the picture is never
// clipped in FIT mode.
static void recalc_view(void)
{
    g_pw = lcd_width();
    g_ph = lcd_height();

    if (g_scale_mode == EMU_SCALE_FILL) {
        // Stretch the whole picture to the panel, ignoring the aspect ratio.
        // No letterbox and no viewport: every source pixel maps into the panel.
        g_out_w = g_pw;
        g_out_h = g_ph;
        g_origin_x = 0;
        g_origin_y = 0;
        g_view_x = 0;
        g_view_y = 0;
        int ew = (g_out_w > 0) ? (g_src_w + g_out_w - 1) / g_out_w : 1;
        int eh = (g_out_h > 0) ? (g_src_h + g_out_h - 1) / g_out_h : 1;
        g_div = ew > eh ? ew : eh;
        if (g_div < 1) g_div = 1;
        g_panel_force = 1;
        return;
    }

    int d = 0;
    switch (g_scale_mode) {
    case EMU_SCALE_1X:      d = 1; break;
    case EMU_SCALE_HALF:    d = 2; break;
    case EMU_SCALE_QUARTER: d = 4; break;
    default:                break;
    }

    if (d) {
        g_div = d;
        g_out_w = (g_src_w + d - 1) / d;
        g_out_h = (g_src_h + d - 1) / d;
    } else {
        fit_scale(&g_out_w, &g_out_h);
        int ew = (g_out_w > 0) ? (g_src_w + g_out_w - 1) / g_out_w : 1;
        int eh = (g_out_h > 0) ? (g_src_h + g_out_h - 1) / g_out_h : 1;
        g_div = ew > eh ? ew : eh;
        if (g_div < 1) g_div = 1;
    }

    if (g_out_w <= g_pw) {
        g_origin_x = (g_pw - g_out_w) / 2;  // smaller: centre, panning disabled
        g_view_x = 0;
    } else {
        int shown = (g_pw * g_src_w) / g_out_w;
        int vmax = g_src_w - shown;
        if (vmax < 0) vmax = 0;
        if (g_view_x > vmax) g_view_x = vmax;
        if (g_view_x < 0) g_view_x = 0;
        g_origin_x = -(g_view_x * g_out_w) / g_src_w;   // clip from top-left
    }

    if (g_out_h <= g_ph) {
        g_origin_y = (g_ph - g_out_h) / 2;
        g_view_y = 0;
    } else {
        int shown = (g_ph * g_src_h) / g_out_h;
        int vmax = g_src_h - shown;
        if (vmax < 0) vmax = 0;
        if (g_view_y > vmax) g_view_y = vmax;
        if (g_view_y < 0) g_view_y = 0;
        g_origin_y = -(g_view_y * g_out_h) / g_src_h;
    }

    g_panel_force = 1;
}

// Average two RGB565 pixels without unpacking (carry-safe 5/6/5 halving).
static inline uint16_t avg565(uint16_t a, uint16_t b)
{
    return (uint16_t)(((a & 0xF7DEu) >> 1) + ((b & 0xF7DEu) >> 1));
}

// Palettes are resolved once per frame instead of per pixel.
static void prepare_palettes(void)
{
    if (g_type == VT_CGA2) {
        static const uint8_t plt0[3] = { 3, 5, 7 };
        static const uint8_t plt1[3] = { 2, 4, 6 };
        const uint8_t *p = g_cga_pal ? plt1 : plt0;
        int hi = g_cga_int ? 8 : 0;
        g_pal_cga4[0] = cga_color565(g_cga_bg);
        g_pal_cga4[1] = cga_color565(p[0] + hi);
        g_pal_cga4[2] = cga_color565(p[1] + hi);
        g_pal_cga4[3] = cga_color565(p[2] + hi);
    } else if (g_type == VT_PLANAR) {
        int changed = 0;
        for (int i = 0; i < 16; i++) {
            uint16_t v = dac_color565(g_attr[i] & 0x3F);
            if (g_pal16[i] != v) {
                g_pal16[i] = v;
                changed = 1;
            }
        }
        if (changed) {
            for (int a = 0; a < 16; a++) {
                uint16_t pa = g_pal16[a];
                for (int b = 0; b < 16; b++)
                    g_pal16_avg[(a << 4) | b] = avg565(pa, g_pal16[b]);
            }
        }
    } else if (g_type == VT_VGA256 && !g_dac565_valid) {
        for (int i = 0; i < 256; i++)
            g_dac565[i] = dac_color565(i);
        g_dac565_valid = 1;
    }
}

// Panel <-> source coordinate helpers. FIT uses a fractional ratio, so both
// directions are rounded instead of assuming an integer divisor.
static inline int src_to_panel_x(int sx)
{
    return g_origin_x + (sx * g_out_w) / g_src_w;
}

static inline int src_to_panel_y(int sy)
{
    return g_origin_y + (sy * g_out_h) / g_src_h;
}

static inline int panel_to_src_x(int px)
{
    return ((px - g_origin_x) * g_src_w) / g_out_w;
}

static inline int panel_to_src_y(int py)
{
    return ((py - g_origin_y) * g_src_h) / g_out_h;
}

// Spread one nibble into four nibbles: bit b -> nibble b. Two lookups turn
// four plane bytes into eight 4-bit palette indices packed in a uint32_t.
static const uint16_t PLANAR_SPREAD4[16] = {
    0x0000, 0x0001, 0x0010, 0x0011, 0x0100, 0x0101, 0x0110, 0x0111,
    0x1000, 0x1001, 0x1010, 0x1011, 0x1100, 0x1101, 0x1110, 0x1111
};

static inline uint32_t planar_spread8(uint8_t v)
{
    return (uint32_t)PLANAR_SPREAD4[v & 15u] |
           ((uint32_t)PLANAR_SPREAD4[v >> 4] << 16);
}

static inline uint32_t planar_pack_colors(uint8_t p0, uint8_t p1,
                                          uint8_t p2, uint8_t p3)
{
    return planar_spread8(p0) | (planar_spread8(p1) << 1) |
           (planar_spread8(p2) << 2) | (planar_spread8(p3) << 3);
}

// One graphics scanline at native source resolution. The presenter scales it
// horizontally afterwards, so the same renderer works for 1:1, 1:2, 1:4 and
// fractional FIT ratios.
static inline void planar_decode_byte(uint16_t *dst,
                                      uint8_t p0, uint8_t p1,
                                      uint8_t p2, uint8_t p3, int n)
{
    uint32_t ci = planar_pack_colors(p0, p1, p2, p3);
    for (int j = 0; j < n; j++) {
        dst[j] = g_pal16[ci >> 28];
        ci <<= 4;
    }
}

static void build_gfx_line(uint16_t *dst, int sy)
{
    const int sw = g_src_w;

    if (g_type == VT_VGA256) {
        const uint8_t *row = mem_ptr(0xA0000u + (uint32_t)sy * 320);
        for (int x = 0; x < sw; x++)
            dst[x] = g_dac565[row[x]];
        return;
    }

    if (g_type == VT_PLANAR) {
        const int bpr = (sw + 7) >> 3;
        uint32_t plane_off = (uint32_t)sy * (uint32_t)bpr;
        if (is_mono_planar()) {
            const uint8_t *q = plane_p0(plane_off);
            for (int b = 0; b < bpr; b++) {
                int x0 = b * 8;
                if (x0 >= sw)
                    break;
                int n = sw - x0;
                if (n > 8) n = 8;
                uint8_t v = q[b];
                for (int j = 0; j < n; j++)
                    dst[x0 + j] = (v & (0x80u >> j)) ? 0xFFFF : 0x0000;
            }
            return;
        }
        if (plane_off + (uint32_t)bpr <= 0x10000u) {
            const uint8_t *q0 = plane_p0(plane_off);
            const uint8_t *q1 = plane_p1(plane_off);
            const uint8_t *q2 = plane_p2(plane_off);
            const uint8_t *q3 = plane_p3(plane_off);
            int cross1 = plane_off < 0x8000u &&
                         plane_off + (uint32_t)bpr > 0x8000u;
            if ((sw & 7) == 0 && (bpr & 3) == 0 &&
                (plane_off & 3u) == 0u && !cross1) {
                const uint32_t *w0 = (const uint32_t *)q0;
                const uint32_t *w1 = (const uint32_t *)q1;
                const uint32_t *w2 = (const uint32_t *)q2;
                const uint32_t *w3 = (const uint32_t *)q3;
                int words = bpr >> 2;
                for (int i = 0; i < words; i++) {
                    uint32_t a0 = w0[i], a1 = w1[i];
                    uint32_t a2 = w2[i], a3 = w3[i];
                    int base = i * 32;
                    planar_decode_byte(dst + base,
                                       (uint8_t)a0, (uint8_t)a1,
                                       (uint8_t)a2, (uint8_t)a3, 8);
                    planar_decode_byte(dst + base + 8,
                                       (uint8_t)(a0 >> 8), (uint8_t)(a1 >> 8),
                                       (uint8_t)(a2 >> 8), (uint8_t)(a3 >> 8), 8);
                    planar_decode_byte(dst + base + 16,
                                       (uint8_t)(a0 >> 16), (uint8_t)(a1 >> 16),
                                       (uint8_t)(a2 >> 16), (uint8_t)(a3 >> 16), 8);
                    planar_decode_byte(dst + base + 24,
                                       (uint8_t)(a0 >> 24), (uint8_t)(a1 >> 24),
                                       (uint8_t)(a2 >> 24), (uint8_t)(a3 >> 24), 8);
                }
            } else if ((sw & 7) == 0 && (bpr & 1) == 0 &&
                       (plane_off & 1u) == 0u && !cross1) {
                const uint16_t *w0 = (const uint16_t *)q0;
                const uint16_t *w1 = (const uint16_t *)q1;
                const uint16_t *w2 = (const uint16_t *)q2;
                const uint16_t *w3 = (const uint16_t *)q3;
                int pairs = bpr >> 1;
                for (int i = 0; i < pairs; i++) {
                    uint16_t a0 = w0[i], a1 = w1[i];
                    uint16_t a2 = w2[i], a3 = w3[i];
                    planar_decode_byte(dst + i * 16,
                                       (uint8_t)a0, (uint8_t)a1,
                                       (uint8_t)a2, (uint8_t)a3, 8);
                    planar_decode_byte(dst + i * 16 + 8,
                                       (uint8_t)(a0 >> 8), (uint8_t)(a1 >> 8),
                                       (uint8_t)(a2 >> 8), (uint8_t)(a3 >> 8), 8);
                }
            } else {
                for (int b = 0; b < bpr; b++) {
                    int x0 = b * 8;
                    if (x0 >= sw)
                        break;
                    int n = sw - x0;
                    if (n > 8) n = 8;
                    planar_decode_byte(dst + x0, q0[b],
                                       cross1 ? plane1_byte(plane_off + (uint32_t)b) : q1[b],
                                       q2[b], q3[b], n);
                }
            }
            return;
        }
    }

    const int ppb = (g_type == VT_CGA2) ? 4 : 8;
    const int bpr = (sw + ppb - 1) / ppb;
    const uint8_t *row = 0;
    uint32_t plane_off = 0;

    if (g_type == VT_CGA2) {
        row = mem_ptr(0xB8000u + (uint32_t)(sy >> 1) * 80 +
                      (uint32_t)(sy & 1) * 0x2000);
    } else if (g_type == VT_PLANAR) {
        plane_off = (uint32_t)sy * bpr;
    } else if (g_type == VT_HGC) {
        row = mem_ptr(0xB0000u + (uint32_t)(sy >> 2) * 90 +
                      (uint32_t)(sy & 3) * 0x2000);
    } else if (g_type == VT_MCGA1) {
        row = mem_ptr(0xA0000u + (uint32_t)sy * 80);
    } else {
        row = mem_ptr(0xB8000u + (uint32_t)(sy >> 1) * 80 +
                      (uint32_t)(sy & 1) * 0x2000);
    }

    for (int b = 0; b < bpr; b++) {
        const int x0 = b * ppb;
        if (x0 >= sw)
            break;
        int n = sw - x0;
        if (n > ppb) n = ppb;

        if (g_type == VT_CGA2) {
            uint8_t v = row[b];
            for (int j = 0; j < n; j++)
                dst[x0 + j] = g_pal_cga4[(v >> (2 * (3 - j))) & 3];
        } else if (g_type == VT_PLANAR) {
            if (is_mono_planar()) {
                uint8_t v = plane_ptr(0, plane_off + (uint32_t)b)[0];
                for (int j = 0; j < n; j++)
                    dst[x0 + j] = (v & (0x80u >> j)) ? 0xFFFF : 0x0000;
            } else {
                uint8_t p0 = plane_ptr(0, plane_off + (uint32_t)b)[0];
                uint8_t p1 = plane_ptr(1, plane_off + (uint32_t)b)[0];
                uint8_t p2 = plane_ptr(2, plane_off + (uint32_t)b)[0];
                uint8_t p3 = plane_ptr(3, plane_off + (uint32_t)b)[0];
                for (int j = 0; j < n; j++) {
                    uint8_t m = (uint8_t)(0x80u >> j);
                    int ci = ((p0 & m) ? 1 : 0) | ((p1 & m) ? 2 : 0) |
                             ((p2 & m) ? 4 : 0) | ((p3 & m) ? 8 : 0);
                    dst[x0 + j] = g_pal16[ci];
                }
            }
        } else {
            uint8_t v = row[b];
            for (int j = 0; j < n; j++)
                dst[x0 + j] = (v & (0x80u >> j)) ? 0xFFFF : 0x0000;
        }
    }
}

static inline void planar_2x_byte(uint16_t *out,
                                  uint8_t a0, uint8_t a1, uint8_t a2, uint8_t a3,
                                  uint8_t b0, uint8_t b1, uint8_t b2, uint8_t b3)
{
    uint32_t pa = planar_pack_colors(a0, a1, a2, a3);
    uint32_t pb = planar_pack_colors(b0, b1, b2, b3);
    for (int i = 0; i < 4; i++) {
        uint8_t ca = (uint8_t)(pa >> 24);
        uint8_t cb = (uint8_t)(pb >> 24);
        out[i] = avg565(g_pal16_avg[ca], g_pal16_avg[cb]);
        pa <<= 8;
        pb <<= 8;
    }
}

// Exact 2x2 planar downscale used for Windows 3.0's 640x480 mode 12h on the
// 320x240 panel: replaces two full 640-pixel source rows + two box_h passes
// with one direct pass, and reads plane bytes as aligned 16-bit words.
static void build_planar_2x_row(uint16_t *dst, int sy)
{
    int bpr = (g_src_w + 7) >> 3;
    uint32_t o0 = (uint32_t)sy * (uint32_t)bpr;
    uint32_t o1 = o0 + (uint32_t)bpr;
    const uint8_t *a0 = plane_p0(o0);
    const uint8_t *a1 = plane_p1(o0);
    const uint8_t *a2 = plane_p2(o0);
    const uint8_t *a3 = plane_p3(o0);
    const uint8_t *b0 = plane_p0(o1);
    const uint8_t *b1 = plane_p1(o1);
    const uint8_t *b2 = plane_p2(o1);
    const uint8_t *b3 = plane_p3(o1);
    int cross1 = ((o0 < 0x8000u && o0 + (uint32_t)bpr > 0x8000u) ||
                  (o1 < 0x8000u && o1 + (uint32_t)bpr > 0x8000u));
    if ((bpr & 3) == 0 && (o0 & 3u) == 0u && !cross1) {
        const uint32_t *wa0 = (const uint32_t *)a0;
        const uint32_t *wa1 = (const uint32_t *)a1;
        const uint32_t *wa2 = (const uint32_t *)a2;
        const uint32_t *wa3 = (const uint32_t *)a3;
        const uint32_t *wb0 = (const uint32_t *)b0;
        const uint32_t *wb1 = (const uint32_t *)b1;
        const uint32_t *wb2 = (const uint32_t *)b2;
        const uint32_t *wb3 = (const uint32_t *)b3;
        int outx = 0;
        for (int i = 0; i < (bpr >> 2); i++) {
            uint32_t ta0 = wa0[i], ta1 = wa1[i];
            uint32_t ta2 = wa2[i], ta3 = wa3[i];
            uint32_t tb0 = wb0[i], tb1 = wb1[i];
            uint32_t tb2 = wb2[i], tb3 = wb3[i];
            planar_2x_byte(dst + outx,
                           (uint8_t)ta0, (uint8_t)ta1,
                           (uint8_t)ta2, (uint8_t)ta3,
                           (uint8_t)tb0, (uint8_t)tb1,
                           (uint8_t)tb2, (uint8_t)tb3);
            outx += 4;
            planar_2x_byte(dst + outx,
                           (uint8_t)(ta0 >> 8), (uint8_t)(ta1 >> 8),
                           (uint8_t)(ta2 >> 8), (uint8_t)(ta3 >> 8),
                           (uint8_t)(tb0 >> 8), (uint8_t)(tb1 >> 8),
                           (uint8_t)(tb2 >> 8), (uint8_t)(tb3 >> 8));
            outx += 4;
            planar_2x_byte(dst + outx,
                           (uint8_t)(ta0 >> 16), (uint8_t)(ta1 >> 16),
                           (uint8_t)(ta2 >> 16), (uint8_t)(ta3 >> 16),
                           (uint8_t)(tb0 >> 16), (uint8_t)(tb1 >> 16),
                           (uint8_t)(tb2 >> 16), (uint8_t)(tb3 >> 16));
            outx += 4;
            planar_2x_byte(dst + outx,
                           (uint8_t)(ta0 >> 24), (uint8_t)(ta1 >> 24),
                           (uint8_t)(ta2 >> 24), (uint8_t)(ta3 >> 24),
                           (uint8_t)(tb0 >> 24), (uint8_t)(tb1 >> 24),
                           (uint8_t)(tb2 >> 24), (uint8_t)(tb3 >> 24));
            outx += 4;
        }
    } else if ((bpr & 1) == 0 && (o0 & 1u) == 0u && !cross1) {
        const uint16_t *wa0 = (const uint16_t *)a0;
        const uint16_t *wa1 = (const uint16_t *)a1;
        const uint16_t *wa2 = (const uint16_t *)a2;
        const uint16_t *wa3 = (const uint16_t *)a3;
        const uint16_t *wb0 = (const uint16_t *)b0;
        const uint16_t *wb1 = (const uint16_t *)b1;
        const uint16_t *wb2 = (const uint16_t *)b2;
        const uint16_t *wb3 = (const uint16_t *)b3;
        int outx = 0;
        for (int i = 0; i < (bpr >> 1); i++) {
            uint16_t ta0 = wa0[i], ta1 = wa1[i];
            uint16_t ta2 = wa2[i], ta3 = wa3[i];
            uint16_t tb0 = wb0[i], tb1 = wb1[i];
            uint16_t tb2 = wb2[i], tb3 = wb3[i];
            planar_2x_byte(dst + outx,
                           (uint8_t)ta0, (uint8_t)ta1,
                           (uint8_t)ta2, (uint8_t)ta3,
                           (uint8_t)tb0, (uint8_t)tb1,
                           (uint8_t)tb2, (uint8_t)tb3);
            outx += 4;
            planar_2x_byte(dst + outx,
                           (uint8_t)(ta0 >> 8), (uint8_t)(ta1 >> 8),
                           (uint8_t)(ta2 >> 8), (uint8_t)(ta3 >> 8),
                           (uint8_t)(tb0 >> 8), (uint8_t)(tb1 >> 8),
                           (uint8_t)(tb2 >> 8), (uint8_t)(tb3 >> 8));
            outx += 4;
        }
    } else {
        int outx = 0;
        for (int b = 0; b < bpr; b++) {
            uint32_t oa = o0 + (uint32_t)b;
            uint32_t ob = o1 + (uint32_t)b;
            planar_2x_byte(dst + outx,
                           a0[b], cross1 ? plane1_byte(oa) : a1[b],
                           a2[b], a3[b],
                           b0[b], cross1 ? plane1_byte(ob) : b1[b],
                           b2[b], b3[b]);
            outx += 4;
        }
    }
}

// Horizontal box filter of one source scanline into a panel line. Every source
// column covered by a panel pixel contributes, so 1-px vertical lines cannot
// fall between samples at any zoom ratio. The letterbox area stays black.
static void box_h_row(const uint16_t *src, uint16_t *dst)
{
    for (int px = 0; px < g_pw; px++)
        dst[px] = 0x0000;

    int x0 = g_origin_x;
    if (x0 < 0) x0 = 0;
    int x1 = g_origin_x + g_out_w;
    if (x1 > g_pw) x1 = g_pw;
    if (x0 >= x1)
        return;

    const int srcw = g_src_w, outw = g_out_w;
    int num = (x0 - g_origin_x) * srcw;
    int q = num / outw;
    int rem = num % outw;
    int step_q = srcw / outw;
    int step_r = srcw % outw;
    for (int px = x0; px < x1; px++) {
        int sx0 = q;
        rem += step_r;
        q += step_q;
        if (rem >= outw) {
            rem -= outw;
            q++;
        }
        int sx1 = q;
        if (sx0 < 0) sx0 = 0;
        if (sx0 >= srcw) sx0 = srcw - 1;
        if (sx1 <= sx0) sx1 = sx0 + 1;
        if (sx1 > srcw) sx1 = srcw;
        uint16_t a = src[sx0];
        for (int sx = sx0 + 1; sx < sx1; sx++)
            a = avg565(a, src[sx]);
        dst[px] = a;
    }
}

// One panel row of a text mode. The pixel -> source mapping is fractional in
// FIT mode, so each panel pixel ORs the glyph columns (and font rows) it
// covers. That keeps 1 px strokes visible when 720x400 is shown at 320x178.
static void build_text_panel_row(uint16_t *dst, int py)
{
    int sy0 = panel_to_src_y(py);
    int sy1 = panel_to_src_y(py + 1);
    if (sy0 < 0) sy0 = 0;
    if (sy0 >= g_src_h) sy0 = g_src_h - 1;
    if (sy1 >= g_src_h) sy1 = g_src_h - 1;
    if (sy1 < sy0) sy1 = sy0;

    // Pick the text row that owns most of this panel row. Using the midpoint
    // avoids dropping the first scanlines of the next cell when a fractional
    // FIT ratio makes one panel row straddle two text rows.
    int syc = (sy0 + sy1) / 2;
    int row = (g_cell_h > 0) ? syc / g_cell_h : 0;
    int gy0 = sy0 - row * g_cell_h;
    int gy1 = sy1 - row * g_cell_h;
    if (gy0 < 0) gy0 = 0;
    if (gy1 >= g_cell_h) gy1 = g_cell_h - 1;

    const font_t *f = g_font;
    if (!f) {
        for (int px = 0; px < g_pw; px++)
            dst[px] = 0x0000;
        return;
    }
    int mda = (g_active_adapter == EMU_ADAPTER_MDA ||
               g_active_adapter == EMU_ADAPTER_HGC || g_mode == 7);
    int blink = g_blink_state;
    uint8_t *base = text_base();

    int ccx = mem_read8(0x450);
    int ccy = mem_read8(0x451);
    int cstart = mem_read8(0x461) & 0x1F;
    int cend = mem_read8(0x460) & 0x1F;
    int has_cursor = (base != 0) && (g_mode != 0);
    if (f->h > 8 && cend <= 7) {
        cstart = cstart * f->h / 8;
        cend = (cend + 1) * f->h / 8 - 1;
    }

    int fy0 = (f->h > 0) ? (gy0 * f->h) / g_cell_h : 0;
    int fy1 = (f->h > 0) ? (gy1 * f->h) / g_cell_h : 0;
    if (fy0 >= f->h) fy0 = f->h - 1;
    if (fy1 >= f->h) fy1 = f->h - 1;

    for (int px = 0; px < g_pw; px++)
        dst[px] = 0x0000;

    int wide9 = (f->w > 8);
    if ((unsigned)row < TEXT_MAX_ROWS)
        g_text_blink[row >> 3] &= (uint8_t)~(1u << (row & 7));

    for (int col = 0; col < g_cols; col++) {
        int sx0 = col * g_cell_w;
        int sx1 = sx0 + g_cell_w;
        if (sx0 >= g_src_w)
            break;
        if (sx1 > g_src_w)
            sx1 = g_src_w;

        int px0 = src_to_panel_x(sx0);
        int px1 = src_to_panel_x(sx1);
        if (px0 < 0) px0 = 0;
        if (px1 > g_pw) px1 = g_pw;
        if (px0 >= px1)
            continue;

        uint8_t ch = ' ', attr = 0x07;
        if (base && row < g_rows) {
            ch = base[(row * g_cols + col) * 2];
            attr = base[(row * g_cols + col) * 2 + 1];
        }
        if (g_blink_enabled && (attr & 0x80))
            text_bit_set(g_text_blink, row);

        uint16_t fg, bg;
        int underline = 0;
        if (mda) {
            fg = (attr & 0x08) ? 0xFFFF : 0xAD55;
            bg = 0x0000;
            underline = ((attr & 0x07) == 0x01);
            if (g_blink_enabled && (attr & 0x80) && !blink)
                fg = bg;
        } else {
            int fi = attr & 0x0F;
            int bi = (attr >> 4) & (g_blink_enabled ? 0x07 : 0x0F);
            if (g_blink_enabled && (attr & 0x80) && !blink)
                fi = bi;
            fg = cga_color565(fi);
            bg = cga_color565(bi);
        }

        // Text-mode mouse cursor: invert the character cell. The
        // caret cell keeps priority so the text cursor stays visible.
        if (g_mouse_visible && row == g_mouse_y && col == g_mouse_x &&
            !(has_cursor && row == ccy && col == ccx)) {
            uint16_t t = fg;
            fg = bg;
            bg = t;
        }

        if (underline && fy1 >= f->h - 1) {
            for (int px = px0; px < px1; px++)
                dst[px] = fg;
            continue;
        }
        if (has_cursor && row == ccy && col == ccx &&
            fy1 >= cstart && fy0 <= cend) {
            if (blink) {
                for (int px = px0; px < px1; px++)
                    dst[px] = fg;
                continue;
            }
        }

        uint32_t bits = 0;
        for (int fy = fy0; fy <= fy1; fy++)
            bits |= f->rows[(uint32_t)ch * f->h + fy];

        for (int px = px0; px < px1; px++) {
            int lo = panel_to_src_x(px);
            int hi = panel_to_src_x(px + 1);
            if (hi <= lo) hi = lo + 1;
            if (lo < sx0) lo = sx0;
            if (hi > sx1) hi = sx1;
            int on = 0;
            for (int sx = lo; sx < hi; sx++) {
                int gx = (sx - sx0) * f->w / g_cell_w;
                if (gx < 0) gx = 0;
                if (gx >= f->w) gx = f->w - 1;
                on |= wide9 ? ((bits >> (8 - gx)) & 1u)
                            : ((bits >> (15 - gx)) & 1u);
            }
            dst[px] = on ? fg : bg;
        }
    }
}

// Always write a rebuilt row. A row-hash skip could mark a row as current even
// when the panel had been overwritten elsewhere (OSD, LCD glitch) and then
// suppress the repair until a forced repaint.
static void present_line(int py)
{
    lcd_write_line_async((uint16_t)py, g_line_dst, g_pw);
    // Hand the other buffer to the next row: the one just queued must not be
    // touched until the next present_line() flushes its transfer.
    g_line_dst = (g_line_dst == g_line) ? g_line_b : g_line;
}

static void present_frame(void)
{
    prepare_palettes();

    // The guest picture owns the whole panel. The optional MIPS indicator is
    // a small top-right overlay composited into the line buffer below, not a
    // row-stealing info strip.

    // Rows that do not need rebuilding are skipped outright: no sampling, no
    // hash, no bus traffic. A text row is rebuilt when the guest wrote into it,
    // when it holds the cursor, or when a blink phase change affects it (blink
    // attributes are recorded per row while the row is drawn). Graphics rows
    // use the write-driven source-line bitmap.
    int blink_toggle = (g_blink_state != g_last_blink);
    g_last_blink = g_blink_state;
    int cursor_row = (g_type == VT_TEXT) ? mem_read8(0x451) : -1;
    if (g_type == VT_TEXT) {
        // The cursor comes from the BDA, not from video memory, so moving it
        // marks no dirty row. Repaint the row it left or the old block stays
        // on the panel beside the new one (the "duplicate cursor" report).
        if (g_last_cursor_row >= 0 && g_last_cursor_row != cursor_row)
            text_bit_set(g_text_dirty, g_last_cursor_row);
        g_last_cursor_row = cursor_row;
    } else {
        g_last_cursor_row = -1;
    }
    int force = g_panel_force || g_mode_dirty || g_gfx_dirty || g_text_dirty_all;
    int planar_2x = (g_type == VT_PLANAR && !is_mono_planar() &&
                     (g_src_w & 7) == 0 &&
                     g_src_w == g_out_w * 2 && g_src_h == g_out_h * 2 &&
                     g_origin_x == 0 && g_origin_y == 0 &&
                     g_out_w == g_pw && g_out_h == g_ph &&
                     (uint32_t)g_src_h * (uint32_t)((g_src_w + 7) >> 3) <= 0x10000u);

    for (int py = 0; py < g_present_bottom && py < g_ph; py++) {
        // Panel row -> source scanline through the scaled picture rectangle;
        // outside it (letterbox or clipped) stays black.
        int sy = -1;
        if (py >= g_origin_y && py < g_origin_y + g_out_h) {
            int s = panel_to_src_y(py);
            if (s < 0)
                s = 0;
            if (s < g_src_h)
                sy = s;
        }
        if (sy < 0) {
            for (int px = 0; px < g_pw; px++)
                g_line_dst[px] = 0x0000;
        } else if (g_type == VT_TEXT) {
            int sy1 = panel_to_src_y(py + 1);
            if (sy1 >= g_src_h) sy1 = g_src_h - 1;
            int syc = (sy + sy1) / 2;
            int row = (g_cell_h > 0) ? syc / g_cell_h : 0;
            int rowforce = force || panel_row_test(py);
            if (!rowforce && !(g_osd_text_dirty && emu_osd_row_active(py)) &&
                !text_bit_get(g_text_dirty, row) && row != cursor_row &&
                !(blink_toggle && text_bit_get(g_text_blink, row)))
                continue;
            build_text_panel_row(g_line_dst, py);
        } else {
            int sy_end = panel_to_src_y(py + 1) - 1;
            if (sy_end < sy)
                sy_end = sy;
            if (sy_end >= g_src_h)
                sy_end = g_src_h - 1;

            int dirty = force || panel_row_test(py) ||
                        (g_osd_text_dirty && emu_osd_row_active(py));
            if (!dirty) {
                for (int y = sy; y <= sy_end; y++) {
                    if (gfx_row_test(y)) {
                        dirty = 1;
                        break;
                    }
                }
            }
            if (!dirty)
                continue;

            // Every source row covered by this panel row contributes. Older
            // code only checked/merged sy and sy+1, so at 1:4 or a fractional
            // FIT ratio a change on sy+2..sy_end stayed hidden until a zoom
            // change forced a full repaint.
            if (planar_2x) {
                build_planar_2x_row(g_line_dst, sy);
            } else {
                build_gfx_line(g_src_line, sy);
                box_h_row(g_src_line, g_line_dst);
                for (int y = sy + 1; y <= sy_end; y++) {
                    build_gfx_line(g_src_line, y);
                    box_h_row(g_src_line, g_src_line2);
                    for (int px = 0; px < g_pw; px++)
                        g_line_dst[px] = avg565(g_line_dst[px], g_src_line2[px]);
                }
            }
        }
        emu_osd_overlay_row(py, g_line_dst, g_pw);
        // Translucent on-screen keyboard (no-op when it is closed or opaque).
        osk_overlay_row(py, g_line_dst, g_pw);
        // Live system-menu overlay (no-op when the menu is closed).
        osd_overlay_row(py, g_line_dst, g_pw);
        present_line(py);
    }

    // Last line still owns the 8080 bus; the frame is not on the panel until
    // this returns. It also makes the present-time measurement below honest.
    lcd_dma_flush();

    // The dirty state was consumed by this frame.
    memset(g_text_dirty, 0, sizeof(g_text_dirty));
    g_text_dirty_all = 0;
    memset(g_row_dirty, 0, sizeof(g_row_dirty));
    g_row_dirty_any = 0;
    g_mouse_last_x = g_mouse_x;
    g_mouse_last_y = g_mouse_y;
    g_panel_force = 0;
    g_osd_text_dirty = 0;
    panel_rows_clear();

    g_frames++;
    uint32_t now = millis();
    if (now - g_fps_ms >= 1000u) {
        g_fps = (g_frames - g_fps_frames) * 1000u / (now - g_fps_ms);
        g_fps_frames = g_frames;
        g_fps_ms = now;
    }
}

// Present at most ~30 fps and only when the guest or the blink phase changed.
void emu_video_tick(void)
{
    if (g_present_hold)
        return;

    uint32_t now = millis();
    int blink = (int)((now / 500u) & 1u);

    // The panel is only sent rows the write tracker saw change. Any path it
    // missed (an old cursor block, a row written through an untracked store)
    // would stay wrong until something forces a full repaint. Once the guest
    // has been quiet for 200 ms, repaint everything once; the cost is one
    // frame and it makes the display self-correcting.
    if (g_video_write_seq == g_last_present_seq) {
        if (!g_repair_done && (now - g_last_gfx_ms) >= 200u) {
            g_repair_done = 1;
            g_panel_force = 1;
            g_mode_dirty = 1;
        }
    } else {
        g_last_gfx_ms = now;
        g_repair_done = 0;
    }

    // The OSD speed text changes about once a second; only then does the
    // overlay band need rebuilding.
    if (emu_osd_repaint_needed())
        g_osd_text_dirty = 1;

    int need = g_panel_force || g_mode_dirty || g_gfx_dirty || g_row_dirty_any ||
               (g_video_write_seq != g_last_present_seq) ||
               (blink != g_blink_state) || g_osd_text_dirty ||
               panel_rows_any();
    if (!need)
        return;
    if (!g_mode_dirty && !panel_rows_any() &&
        (now - g_last_present_ms) < g_frame_interval_ms)
        return;

    g_blink_state = blink;
    present_frame();
    g_panel_force = 0;
    g_last_present_seq = g_video_write_seq;
    g_mode_dirty = 0;
    g_gfx_dirty = 0;
    g_last_present_ms = millis();
}

// ---------------------------------------------------------------------------
// Scale / viewport API (firmware OSD, protocol and board keys)
// ---------------------------------------------------------------------------
void emu_video_set_scale(int mode)
{
    if (mode < 0 || mode > EMU_SCALE_FILL)
        mode = EMU_SCALE_FIT;
    g_scale_mode = mode;
    g_view_x = 0;
    g_view_y = 0;
    recalc_view();
    g_mode_dirty = 1;
}

int emu_video_scale_mode(void) { return g_scale_mode; }
int emu_video_div(void) { return g_div; }

void emu_video_pan(int dx, int dy)
{
    g_view_x += dx;
    g_view_y += dy;
    recalc_view();
    g_mode_dirty = 1;
}

void emu_video_set_view(int x, int y)
{
    g_view_x = x;
    g_view_y = y;
    recalc_view();
    g_mode_dirty = 1;
}

void emu_video_view(int *x, int *y)
{
    if (x) *x = g_view_x;
    if (y) *y = g_view_y;
}

void emu_video_source_size(int *w, int *h)
{
    if (w) *w = g_src_w;
    if (h) *h = g_src_h;
}

void emu_video_output_size(int *w, int *h)
{
    if (w) *w = g_out_w;
    if (h) *h = g_out_h;
}

void emu_video_force_full(void)
{
    g_panel_force = 1;
    g_mode_dirty = 1;
}

void emu_video_force_rows(int y0, int y1)
{
    if (y0 < 0)
        y0 = 0;
    if (y1 >= LCD_PANEL_H)
        y1 = LCD_PANEL_H - 1;
    for (int y = y0; y <= y1; y++)
        panel_row_set(y);
}

// Freeze the panel (LCD self-test on screen); clearing it repaints the guest.
void emu_video_set_hold(int on)
{
    g_present_hold = on ? 1 : 0;
    if (!g_present_hold)
        emu_video_force_full();
}

// Stop presenting below y so an overlay can own the bottom of the panel while
// the guest keeps running in the rows above. Expanding the limit repaints the
// whole picture, which also erases the overlay.
void emu_video_set_bottom_limit(int y)
{
    if (y < 0) y = 0;
    if (y > LCD_PANEL_H) y = LCD_PANEL_H;
    if (y == g_present_bottom)
        return;
    g_present_bottom = y;
    emu_video_force_full();
}

// Touch -> mouse: map a panel point through the current zoom and viewport to
// guest screen pixels. Use rounded division here (the renderer's sampling can
// keep truncating): repeated flooring in touch_read -> panel_to_source ->
// 640x400 -> device coordinates accumulates a visible offset, especially in
// the 2x scaled 640x480 mode.
static inline int round_div(long num, int den)
{
    if (den <= 0)
        return 0;
    if (num >= 0)
        return (int)((num + den / 2) / den);
    return -(int)((-num + den / 2) / den);
}

void emu_video_panel_to_source(int px, int py, int *sx, int *sy)
{
    if (sx) {
        int x = round_div((long)(px - g_origin_x) * g_src_w, g_out_w);
        if (x < 0) x = 0;
        if (x >= g_src_w) x = g_src_w - 1;
        *sx = x;
    }
    if (sy) {
        int y = round_div((long)(py - g_origin_y) * g_src_h, g_out_h);
        if (y < 0) y = 0;
        if (y >= g_src_h) y = g_src_h - 1;
        *sy = y;
    }
}

uint32_t emu_video_frames(void) { return g_frames; }
uint32_t emu_video_fps(void) { return g_fps; }

static void refresh_interval_update(void)
{
    uint32_t fps = (uint32_t)g_refresh_fps;
    g_frame_interval_ms = (1000u + fps / 2u) / fps;
    if (!g_frame_interval_ms)
        g_frame_interval_ms = 1;
}

int emu_video_refresh_rate(void)
{
    return g_refresh_fps;
}

void emu_video_set_refresh_rate(int fps)
{
    switch (fps) {
    case 5:
    case 10:
    case 24:
    case 30:
    case 48:
    case 60:
        break;
    default:
        fps = 30;
        break;
    }
    g_refresh_fps = fps;
    refresh_interval_update();
}

// ---------------------------------------------------------------------------
// Pixel access (INT 10h AH=0C/0D and BIOS text in graphics modes)
// ---------------------------------------------------------------------------
static void write_pixel(int x, int y, uint8_t color)
{
    if (x < 0 || y < 0 || x >= g_src_w || y >= g_src_h)
        return;
    g_video_write_seq++;
    g_video_write_bytes++;
    if (g_video_row_mode)
        gfx_row_set(y);
    else
        g_gfx_dirty = 1;

    if (g_type == VT_CGA2) {
        uint32_t off = (uint32_t)(y >> 1) * 80 + (uint32_t)(y & 1) * 0x2000 + (x >> 2);
        uint8_t *p = mem_ptr(0xB8000 + off);
        int sh = 6 - 2 * (x & 3);
        *p = (uint8_t)((*p & ~(3 << sh)) | ((color & 3) << sh));
    } else if (g_type == VT_CGA1) {
        uint32_t off = (uint32_t)(y >> 1) * 80 + (uint32_t)(y & 1) * 0x2000 + (x >> 3);
        uint8_t *p = mem_ptr(0xB8000 + off);
        uint8_t m = (uint8_t)(0x80 >> (x & 7));
        if (color & 1) *p |= m; else *p &= (uint8_t)~m;
    } else if (g_type == VT_HGC) {
        uint32_t off = (uint32_t)(y >> 2) * 90 + (uint32_t)(y & 3) * 0x2000 + (x >> 3);
        uint8_t *p = mem_ptr(0xB0000 + off);
        uint8_t m = (uint8_t)(0x80 >> (x & 7));
        if (color & 1) *p |= m; else *p &= (uint8_t)~m;
    } else if (g_type == VT_VGA256) {
        mem_ptr(0xA0000 + (uint32_t)y * 320 + x)[0] = color;
    } else if (g_type == VT_MCGA1) {
        uint8_t *p = mem_ptr(0xA0000 + (uint32_t)y * 80 + (x >> 3));
        uint8_t m = (uint8_t)(0x80 >> (x & 7));
        if (color & 1) *p |= m; else *p &= (uint8_t)~m;
    } else if (g_type == VT_PLANAR) {
        int bpr = (g_src_w + 7) / 8;
        uint32_t o = (uint32_t)y * bpr + (x >> 3);
        uint8_t m = (uint8_t)(0x80 >> (x & 7));
        if (is_mono_planar()) {
            uint8_t *p = mem_ptr(0xA0000 + o);
            if (color & 1) *p |= m; else *p &= (uint8_t)~m;
        } else {
            for (int p = 0; p < 4; p++) {
                uint8_t *d = plane_ptr(p, o);
                if (color & (1 << p)) *d |= m; else *d &= (uint8_t)~m;
            }
        }
    }
}

static uint8_t read_pixel(int x, int y)
{
    if (x < 0 || y < 0 || x >= g_src_w || y >= g_src_h)
        return 0;
    if (g_type == VT_CGA2) {
        uint32_t off = (uint32_t)(y >> 1) * 80 + (uint32_t)(y & 1) * 0x2000 + (x >> 2);
        return (mem_ptr(0xB8000 + off)[0] >> (6 - 2 * (x & 3))) & 3;
    }
    if (g_type == VT_CGA1) {
        uint32_t off = (uint32_t)(y >> 1) * 80 + (uint32_t)(y & 1) * 0x2000 + (x >> 3);
        return (mem_ptr(0xB8000 + off)[0] & (0x80 >> (x & 7))) ? 1 : 0;
    }
    if (g_type == VT_HGC) {
        uint32_t off = (uint32_t)(y >> 2) * 90 + (uint32_t)(y & 3) * 0x2000 + (x >> 3);
        return (mem_ptr(0xB0000 + off)[0] & (0x80 >> (x & 7))) ? 1 : 0;
    }
    if (g_type == VT_VGA256)
        return mem_ptr(0xA0000 + (uint32_t)y * 320 + x)[0];
    if (g_type == VT_MCGA1)
        return (mem_ptr(0xA0000 + (uint32_t)y * 80 + (x >> 3))[0] & (0x80 >> (x & 7))) ? 1 : 0;
    if (g_type == VT_PLANAR) {
        int bpr = (g_src_w + 7) / 8;
        uint32_t o = (uint32_t)y * bpr + (x >> 3);
        uint8_t m = (uint8_t)(0x80 >> (x & 7));
        if (is_mono_planar())
            return (mem_ptr(0xA0000 + o)[0] & m) ? 1 : 0;
        int ci = 0;
        for (int p = 0; p < 4; p++)
            if (plane_ptr(p, o)[0] & m)
                ci |= (1 << p);
        return (uint8_t)ci;
    }
    return 0;
}

static void bios_draw_char(int col, int row, uint8_t ch, uint8_t attr,
                           int transparent)
{
    int x0 = col * g_cell_w;
    int y0 = row * g_cell_h;
    if (x0 >= g_src_w || y0 >= g_src_h)
        return;
    const font_t *f = g_font;
    int gw = f->w, gh = f->h;
    if (gw > g_cell_w) gw = g_cell_w;
    if (gh > g_cell_h) gh = g_cell_h;
    int mda = (g_active_adapter == EMU_ADAPTER_MDA ||
               g_active_adapter == EMU_ADAPTER_HGC || g_type == VT_HGC);
    int xor_mode = !mda && (attr & 0x80);
    uint8_t fg, bg;
    if (mda) { fg = 1; bg = 0; }
    else if (xor_mode) { fg = attr & 0x7F; bg = 0; }
    else { fg = attr & 0x0F; bg = (attr >> 4) & 0x0F; }
    int wide9 = (f->w > 8);
    const uint16_t *rows = f->rows + (uint32_t)ch * f->h;
    for (int gy = 0; gy < gh; gy++) {
        uint32_t bits = rows[gy];
        for (int gx = 0; gx < gw; gx++) {
            int on = wide9 ? ((bits >> (8 - gx)) & 1)
                           : ((bits >> (15 - gx)) & 1);
            int px = x0 + gx, py = y0 + gy;
            if (xor_mode) {
                if (on)
                    write_pixel(px, py, (uint8_t)(read_pixel(px, py) ^ fg));
            } else if (transparent) {
                if (on)
                    write_pixel(px, py, fg);
            } else {
                write_pixel(px, py, on ? fg : bg);
            }
        }
    }
    if (mda && ((attr & 0x07) == 0x01)) {
        int py = y0 + g_cell_h - 1;
        for (int gx = 0; gx < g_cell_w && x0 + gx < g_src_w; gx++)
            write_pixel(x0 + gx, py, fg);
    }
}

static void bios_scroll(int lines, int left, int top, int right, int bottom,
                        uint8_t attr)
{
    int x0 = left * g_cell_w;
    int x1 = (right + 1) * g_cell_w;
    int y0 = top * g_cell_h;
    int y1 = (bottom + 1) * g_cell_h;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > g_src_w) x1 = g_src_w;
    if (y1 > g_src_h) y1 = g_src_h;
    if (x0 >= x1 || y0 >= y1)
        return;
    int mda = (g_active_adapter == EMU_ADAPTER_MDA ||
               g_active_adapter == EMU_ADAPTER_HGC || g_type == VT_HGC);
    uint8_t bg = mda ? 0 : (uint8_t)((attr >> 4) & 0x0F);
    int px = lines * g_cell_h;
    int height = y1 - y0;
    if (lines == 0 || px >= height || -px >= height) {
        for (int y = y0; y < y1; y++)
            for (int x = x0; x < x1; x++)
                write_pixel(x, y, bg);
        return;
    }
    if (px > 0) {
        for (int y = y0; y < y1 - px; y++)
            for (int x = x0; x < x1; x++)
                write_pixel(x, y, read_pixel(x, y + px));
        for (int y = y1 - px; y < y1; y++)
            for (int x = x0; x < x1; x++)
                write_pixel(x, y, bg);
    } else {
        int n = -px;
        for (int y = y1 - 1; y >= y0 + n; y--)
            for (int x = x0; x < x1; x++)
                write_pixel(x, y, read_pixel(x, y - n));
        for (int y = y0; y < y0 + n; y++)
            for (int x = x0; x < x1; x++)
                write_pixel(x, y, bg);
    }
}

// ---------------------------------------------------------------------------
// Planar VRAM access hooks
// ---------------------------------------------------------------------------
static uint8_t planar_read_value(uint32_t o)
{
    const planar_cfg_t *c = &g_pc;
    if (c->read_mode) {
        uint8_t compare = c->compare;
        uint8_t dont_care = c->dont_care;
        uint8_t acc = 0;
        for (int p = 0; p < 4; p++) {
            uint8_t t = plane_ptr(p, o)[0];
            if (compare & (1 << p))
                t = (uint8_t)~t;
            if (!(dont_care & (1 << p)))
                t = 0;
            acc |= t;
        }
        return (uint8_t)~acc;
    }
    int p = c->read_plane;
    if (c->odd_even)
        p = (p & ~1) | (int)(o & 1);
    return plane_ptr(p, o)[0];
}

int emu_video_read8(unsigned int addr, unsigned char *out)
{
    if (g_type != VT_PLANAR || is_mono_planar())
        return 0;
    if (addr < 0xA0000u || addr >= 0xB0000u)
        return 0;
    uint32_t o = addr - 0xA0000u;
    for (int p = 0; p < 4; p++)
        g_latch[p] = plane_ptr(p, o)[0];
    *out = planar_read_value(o);
    return 1;
}

// 16-bit CPU read from planar VRAM. The latches capture the first byte only
// (the conventional VGA behaviour expected by Windows GDI): the second byte
// is returned without touching them, so a following write-mode-1 or masked
// write operates on the latches from the read, not on the destination.
int emu_video_read16(unsigned int addr, unsigned short *out)
{
    if (g_type != VT_PLANAR || is_mono_planar())
        return 0;
    if (addr < 0xA0000u || addr + 1u >= 0xB0000u)
        return 0;
    uint32_t o = addr - 0xA0000u;
    for (int p = 0; p < 4; p++)
        g_latch[p] = plane_ptr(p, o)[0];
    unsigned int lo = planar_read_value(o);
    unsigned int hi = planar_read_value(o + 1);
    *out = (unsigned short)(lo | (hi << 8));
    return 1;
}

int emu_video_write8(unsigned int addr, unsigned char value)
{
    if (g_type != VT_PLANAR || is_mono_planar())
        return 0;
    if (addr < 0xA0000u || addr >= 0xB0000u)
        return 0;
    uint32_t o = addr - 0xA0000u;

    // The four plane latches are loaded by CPU reads of A0000 only. Write
    // cycles must NOT reload them: write mode 1 copies the latched bytes from
    // the last read, and the ALU/bit-mask paths are specified to operate on
    // those same latches. Windows GDI relies on this for its read-modify-write
    // raster operations; reloading from the destination here produced holes
    // and stripes in window backgrounds and made the mouse cursor disappear.
    planar_write_byte(o, value);

    g_video_write_bytes++;
    g_video_write_seq++;
    if (g_video_row_mode) {
        int y = gfx_row_of(addr);
        if (y >= 0)
            gfx_row_set(y);
        else
            g_gfx_dirty = 1;
    } else {
        g_gfx_dirty = 1;
    }
    return 1;
}

int emu_video_write16(unsigned int addr, unsigned short value)
{
    if (g_type != VT_PLANAR || is_mono_planar())
        return 0;
    if (addr < 0xA0000u || addr + 1u >= 0xB0000u)
        return 0;
    uint32_t o = addr - 0xA0000u;
    planar_write_byte(o, (uint8_t)(value & 0xFF));
    planar_write_byte(o + 1u, (uint8_t)(value >> 8));
    g_video_write_bytes += 2;
    if (g_video_row_mode)
        emu_video_note_write_range(addr, 2);
    else
        g_gfx_dirty = 1;
    return 1;
}

// ---------------------------------------------------------------------------
// I/O ports
// ---------------------------------------------------------------------------
static uint16_t status_retrace(void)
{
    uint32_t us = video_us();
    uint32_t hpos, fpos;
    uint32_t h_ret, f_ret;
    // Periods/limits from the previous runtime divisions:
    //   31469/60/1400 -> 31us/16666us, hpos*10>=248 => hpos>=25, fpos>=15266
    //   18432/50/1100 -> 54us/20000us, hpos*10>=432 => hpos>=44, fpos>=18900
    //   15734/60/1150 -> 63us/16666us, hpos*10>=504 => hpos>=51, fpos>=15516
    //   21850/60/1200 -> 45us/16666us, hpos*10>=360 => hpos>=36, fpos>=15466
    switch (g_active_adapter) {
    case EMU_ADAPTER_MDA:
    case EMU_ADAPTER_HGC:
        hpos = us % 54u;
        fpos = us % 20000u;
        h_ret = 44u;
        f_ret = 18900u;
        break;
    case EMU_ADAPTER_CGA:
        hpos = us % 63u;
        fpos = us % 16666u;
        h_ret = 51u;
        f_ret = 15516u;
        break;
    case EMU_ADAPTER_EGA:
        hpos = us % 45u;
        fpos = us % 16666u;
        h_ret = 36u;
        f_ret = 15466u;
        break;
    default:
        hpos = us % 31u;
        fpos = us % 16666u;
        h_ret = 25u;
        f_ret = 15266u;
        break;
    }
    if (fpos >= f_ret)
        return 0x09;
    if (hpos >= h_ret)
        return 0x01;
    return 0x00;
}

unsigned char emu_video_io_read(unsigned int port, unsigned char raw)
{
    if (port == 0x3DA || port == 0x3BA) {
        g_attr_flipflop = 0;
        return (unsigned char)status_retrace();
    }
    if (port == 0x3B5 || port == 0x3D5)
        return g_crtc[g_crtc_index & 0x1F];
    if (port == 0x3C5)
        return g_seq[g_seq_index & 7];
    if (port == 0x3CF)
        return g_gfx[g_gfx_index & 15];
    if (port == 0x3C0 || port == 0x3C1)
        return g_attr[g_attr_index & 31];
    if (port == 0x3C9) {
        int v = g_dac[g_dac_index & 0xFF][g_dac_comp & 3];
        if (++g_dac_comp >= 3) {
            g_dac_comp = 0;
            g_dac_index++;
        }
        return (unsigned char)v;
    }
    if (port == 0x3C6)
        return g_dac_mask;
    if (port == 0x3C7 || port == 0x3C8)
        return (unsigned char)g_dac_index;
    return raw;
}

void emu_video_io_write(unsigned int port, unsigned char value)
{
    if (port == 0x3B4 || port == 0x3D4) {
        g_crtc_index = value & 0x1F;
    } else if (port == 0x3B5 || port == 0x3D5) {
        g_crtc[g_crtc_index & 0x1F] = value;
        g_gfx_dirty = 1;
        if (g_crtc_index == 0x0C || g_crtc_index == 0x0D)
            text_touch_all();       // start address changed: whole screen shifts
    } else if (port == 0x3D9) {
        g_cga_bg = value & 0x0F;
        g_cga_pal = (value >> 4) & 1;
        g_cga_int = (value >> 5) & 1;
        g_gfx_dirty = 1;
    } else if (port == 0x3D8) {
        /* CGA mode control: mode changes arrive through INT 10h. */
    } else if (port == 0x3B8 || port == 0x3BF) {
        // A write to the Hercules configuration/mode port is also a reliable
        // "this is an HGC" hint when the adapter selection is Auto.
        if (g_adapter_cfg == EMU_ADAPTER_AUTO && g_active_adapter == EMU_ADAPTER_MDA)
            g_active_adapter = EMU_ADAPTER_HGC;
        if (g_active_adapter == EMU_ADAPTER_HGC) {
            int g = (value & 0x02) != 0;
            if (g != g_hgc_graphics) {
                g_hgc_graphics = g;
                if (g) {
                    g_type = VT_HGC;
                    set_geometry(80, 25, &F_MDA9, 9, 14, 1, 1, 0xB0000, 0x10000);
                    g_src_w = 720;
                    g_src_h = 348;
                    recalc_view();
                    memset(mem_ptr(0xB0000), 0, 0x8000);
                } else {
                    apply_mode(7);
                }
                g_gfx_dirty = 1;
            }
        }
    } else if (port == 0x3C6) {
        g_dac_mask = value;
    } else if (port == 0x3C7) {
        g_dac_index = value;
        g_dac_comp = 0;
    } else if (port == 0x3C8) {
        g_dac_index = value;
        g_dac_comp = 0;
    } else if (port == 0x3C9) {
        g_dac[g_dac_index & 0xFF][g_dac_comp & 3] = (uint8_t)(value & 0x3F);
        if (++g_dac_comp >= 3) {
            g_dac_comp = 0;
            g_dac_index++;
        }
        g_dac565_valid = 0;
        g_gfx_dirty = 1;
    } else if (port == 0x3C4) {
        g_seq_index = value & 7;
    } else if (port == 0x3C5) {
        g_seq[g_seq_index & 7] = value;
        planar_cfg_update();
        g_gfx_dirty = 1;
    } else if (port == 0x3CE) {
        g_gfx_index = value & 15;
    } else if (port == 0x3CF) {
        g_gfx[g_gfx_index & 15] = value;
        planar_cfg_update();
        g_gfx_dirty = 1;
    } else if (port == 0x3C0) {
        if (!g_attr_flipflop) {
            g_attr_index = value & 31;
            g_attr_flipflop = 1;
        } else {
            g_attr[g_attr_index & 31] = value;
            g_attr_flipflop = 0;
            g_gfx_dirty = 1;
        }
    }
}

// ---------------------------------------------------------------------------
// INT 10h
// ---------------------------------------------------------------------------
static int bda_cols(void)
{
    int c = mem_read16(0x44A);
    return c > 0 ? c : 80;
}

static int bda_rows(void)
{
    int r = mem_read8(0x484) + 1;
    return (r > 0 && r <= 60) ? r : 25;
}

static uint8_t *int10_vram(void)
{
    return text_base();
}

static void int10_clear_page(uint8_t attr)
{
    uint8_t *base = int10_vram();
    int cells = bda_cols() * bda_rows();
    if (cells < 2000) cells = 2000;
    for (int i = 0; i < cells; i++) {
        base[i * 2] = ' ';
        base[i * 2 + 1] = attr;
    }
}

static void int10_write_cell(int x, int y, uint8_t ch, uint8_t attr, int transparent)
{
    int c = bda_cols(), r = bda_rows();
    if (x < 0 || y < 0 || x >= c || y >= r)
        return;
    if (g_type != VT_TEXT) {
        bios_draw_char(x, y, ch, attr, transparent);
        return;
    }
    uint8_t *p = int10_vram() + (uint32_t)(y * c + x) * 2;
    p[0] = ch;
    p[1] = attr;
    g_video_write_seq++;
}

static void int10_scroll_up(int lines, int left, int top, int right, int bottom,
                            uint8_t attr)
{
    int c = bda_cols(), r = bda_rows();
    if (left < 0) left = 0;
    if (top < 0) top = 0;
    if (right >= c) right = c - 1;
    if (bottom >= r) bottom = r - 1;
    if (left > right || top > bottom)
        return;
    if (g_type != VT_TEXT) {
        int n = lines;
        if (n <= 0 || n > bottom - top + 1)
            n = bottom - top + 1;
        bios_scroll(n, left, top, right, bottom, attr);
        return;
    }
    text_touch_all();
    uint8_t *base = int10_vram();
    int width = right - left + 1;
    int height = bottom - top + 1;
    if (lines <= 0 || lines > height) {
        for (int y = top; y <= bottom; y++)
            for (int x = left; x <= right; x++)
                int10_write_cell(x, y, ' ', attr, 0);
        return;
    }
    for (int y = top; y <= bottom - lines; y++)
        memmove(base + (uint32_t)(y * c + left) * 2,
                base + (uint32_t)((y + lines) * c + left) * 2,
                (uint32_t)width * 2);
    for (int y = bottom - lines + 1; y <= bottom; y++)
        for (int x = left; x <= right; x++)
            int10_write_cell(x, y, ' ', attr, 0);
}

static void int10_scroll_down(int lines, int left, int top, int right, int bottom,
                              uint8_t attr)
{
    int c = bda_cols(), r = bda_rows();
    if (left < 0) left = 0;
    if (top < 0) top = 0;
    if (right >= c) right = c - 1;
    if (bottom >= r) bottom = r - 1;
    if (left > right || top > bottom)
        return;
    if (g_type != VT_TEXT) {
        int n = lines;
        if (n <= 0 || n > bottom - top + 1)
            n = bottom - top + 1;
        bios_scroll(-n, left, top, right, bottom, attr);
        return;
    }
    text_touch_all();
    uint8_t *base = int10_vram();
    int width = right - left + 1;
    int height = bottom - top + 1;
    if (lines <= 0 || lines > height) {
        for (int y = top; y <= bottom; y++)
            for (int x = left; x <= right; x++)
                int10_write_cell(x, y, ' ', attr, 0);
        return;
    }
    for (int y = bottom; y >= top + lines; y--)
        memmove(base + (uint32_t)(y * c + left) * 2,
                base + (uint32_t)((y - lines) * c + left) * 2,
                (uint32_t)width * 2);
    for (int y = top; y < top + lines; y++)
        for (int x = left; x <= right; x++)
            int10_write_cell(x, y, ' ', attr, 0);
}

static void int10_teletype(uint8_t ch)
{
    int x = mem_read8(0x450);
    int y = mem_read8(0x451);
    int c = bda_cols(), r = bda_rows();

    if (ch == 0x0D) {
        x = 0;
    } else if (ch == 0x0A) {
        if (++y >= r) {
            int10_scroll_up(1, 0, 0, c - 1, r - 1, 0x07);
            y = r - 1;
        }
    } else if (ch == 0x08) {
        if (x > 0) x--;
    } else if (ch == 0x09) {
        x = (x + 8) & ~7;
        if (x >= c) {
            x = 0;
            if (++y >= r) {
                int10_scroll_up(1, 0, 0, c - 1, r - 1, 0x07);
                y = r - 1;
            }
        }
    } else if (ch == 0x07) {
        emu_sound_beep();
    } else {
        uint8_t attr = 0x07;
        if (g_type == VT_TEXT && x >= 0 && x < c && y >= 0 && y < r)
            attr = int10_vram()[(uint32_t)(y * c + x) * 2 + 1];
        int10_write_cell(x, y, ch, attr, 0);
        if (++x >= c) {
            x = 0;
            if (++y >= r) {
                int10_scroll_up(1, 0, 0, c - 1, r - 1, 0x07);
                y = r - 1;
            }
        }
    }
    mem_write8(0x450, (unsigned char)x);
    mem_write8(0x451, (unsigned char)y);
}

int emu_video_int10(void)
{
    uint8_t ah = regs8[REG_AH];
    uint8_t al = regs8[REG_AL];

    switch (ah) {
    case 0x00:
        apply_mode(al & 0x7F);
        return 1;
    case 0x01:
        mem_write8(0x461, regs8[REG_CH]);
        mem_write8(0x460, regs8[REG_CL]);
        return 1;
    case 0x02:
        mem_write8(0x450, regs8[REG_DL]);
        mem_write8(0x451, regs8[REG_DH]);
        return 1;
    case 0x03:
        regs16[REG_DX] = (unsigned short)((mem_read8(0x451) << 8) | mem_read8(0x450));
        regs16[REG_CX] = (unsigned short)((mem_read8(0x461) << 8) | mem_read8(0x460));
        return 1;
    case 0x05:
        mem_write8(0x462, al & 7);
        return 1;
    case 0x06:
        int10_scroll_up(al, regs8[REG_CL], regs8[REG_CH],
                        regs8[REG_DL], regs8[REG_DH], regs8[REG_BH]);
        return 1;
    case 0x07:
        int10_scroll_down(al, regs8[REG_CL], regs8[REG_CH],
                          regs8[REG_DL], regs8[REG_DH], regs8[REG_BH]);
        return 1;
    case 0x08: {
        int x = mem_read8(0x450), y = mem_read8(0x451);
        uint8_t ch = ' ', attr = 0x07;
        if (g_type == VT_TEXT && x < bda_cols() && y < bda_rows()) {
            uint8_t *p = int10_vram() + (uint32_t)(y * bda_cols() + x) * 2;
            ch = p[0];
            attr = p[1];
        }
        regs16[REG_AX] = (unsigned short)((attr << 8) | ch);
        return 1;
    }
    case 0x09:
    case 0x0A: {
        int x = mem_read8(0x450), y = mem_read8(0x451);
        int count = regs16[REG_CX];
        uint8_t ch = al;
        uint8_t attr = regs8[REG_BL];
        if (ah == 0x0A && g_type == VT_TEXT) {
            uint8_t *base = int10_vram();
            int c = bda_cols(), r = bda_rows();
            for (int i = 0; i < count; i++) {
                int cx = x + i;
                if (cx >= 0 && cx < c && y >= 0 && y < r)
                    base[(uint32_t)(y * c + cx) * 2] = ch;
            }
            return 1;
        }
        for (int i = 0; i < count; i++)
            int10_write_cell(x + i, y, ch, attr, ah == 0x0A && g_type != VT_TEXT);
        return 1;
    }
    case 0x0B:
        g_cga_bg = regs8[REG_BL] & 0x0F;
        g_cga_pal = (regs8[REG_BL] >> 4) & 1;
        g_cga_int = (regs8[REG_BL] >> 5) & 1;
        g_gfx_dirty = 1;
        return 1;
    case 0x0C: {
        int x = regs16[REG_CX];
        int y = regs16[REG_DX];
        uint8_t color = al;
        if (color & 0x80)
            write_pixel(x, y, (uint8_t)(read_pixel(x, y) ^ (color & 0x7F)));
        else
            write_pixel(x, y, color);
        return 1;
    }
    case 0x0D:
        regs8[REG_AL] = read_pixel(regs16[REG_CX], regs16[REG_DX]);
        return 1;
    case 0x0E:
        int10_teletype(al);
        return 1;
    case 0x0F:
        regs16[REG_AX] = (unsigned short)((bda_cols() << 8) | mem_read8(0x449));
        regs8[REG_BH] = mem_read8(0x462);
        return 1;
    case 0x10:
        switch (al) {
        case 0x00:
            g_attr[regs8[REG_BL] & 31] = regs8[REG_BH];
            g_gfx_dirty = 1;
            break;
        case 0x01:
            g_attr[0x11] = regs8[REG_BH];
            g_gfx_dirty = 1;
            break;
        case 0x02: {
            uint32_t addr = ((uint32_t)regs16[REG_ES] << 4) + regs16[REG_DX];
            for (int i = 0; i < 16; i++)
                g_attr[i] = mem_read8(addr + i);
            g_attr[0x11] = mem_read8(addr + 16);
            g_gfx_dirty = 1;
            break;
        }
        case 0x03:
            g_blink_enabled = (regs8[REG_BL] == 0);
            g_gfx_dirty = 1;
            text_touch_all();
            break;
        case 0x07:
            regs8[REG_BH] = g_attr[regs8[REG_BL] & 31];
            break;
        case 0x08:
            regs8[REG_BH] = g_attr[0x11];
            break;
        case 0x09: {
            uint32_t addr = ((uint32_t)regs16[REG_ES] << 4) + regs16[REG_DX];
            for (int i = 0; i < 16; i++)
                mem_write8(addr + i, g_attr[i]);
            mem_write8(addr + 16, g_attr[0x11]);
            break;
        }
        case 0x10:
            g_dac[regs8[REG_BL] & 0xFF][0] = regs8[REG_DH] & 0x3F;
            g_dac[regs8[REG_BL] & 0xFF][1] = regs8[REG_CH] & 0x3F;
            g_dac[regs8[REG_BL] & 0xFF][2] = regs8[REG_CL] & 0x3F;
            g_dac565_valid = 0;
            g_gfx_dirty = 1;
            break;
        case 0x12: {
            int first = regs8[REG_BL];
            int count = regs16[REG_CX];
            uint32_t addr = ((uint32_t)regs16[REG_ES] << 4) + regs16[REG_DX];
            for (int i = 0; i < count; i++) {
                g_dac[(first + i) & 0xFF][0] = mem_read8(addr + i * 3) & 0x3F;
                g_dac[(first + i) & 0xFF][1] = mem_read8(addr + i * 3 + 1) & 0x3F;
                g_dac[(first + i) & 0xFF][2] = mem_read8(addr + i * 3 + 2) & 0x3F;
            }
            g_dac565_valid = 0;
            g_gfx_dirty = 1;
            break;
        }
        case 0x15:
            regs8[REG_DH] = g_dac[regs8[REG_BL] & 0xFF][0];
            regs8[REG_CH] = g_dac[regs8[REG_BL] & 0xFF][1];
            regs8[REG_CL] = g_dac[regs8[REG_BL] & 0xFF][2];
            break;
        case 0x17: {
            int first = regs8[REG_BL];
            int count = regs16[REG_CX];
            uint32_t addr = ((uint32_t)regs16[REG_ES] << 4) + regs16[REG_DX];
            for (int i = 0; i < count; i++) {
                mem_write8(addr + i * 3, g_dac[(first + i) & 0xFF][0]);
                mem_write8(addr + i * 3 + 1, g_dac[(first + i) & 0xFF][1]);
                mem_write8(addr + i * 3 + 2, g_dac[(first + i) & 0xFF][2]);
            }
            break;
        }
        default:
            break;
        }
        return 1;
    case 0x13: {
        int count = regs16[REG_CX];
        int x = regs8[REG_DL];
        int y = regs8[REG_DH];
        uint32_t addr = ((uint32_t)regs16[REG_ES] << 4) + regs16[REG_BP];
        uint8_t attr = regs8[REG_BL];
        int per_char = (al & 2) != 0;
        int c = bda_cols(), r = bda_rows();
        for (int i = 0; i < count; i++) {
            uint8_t ch = per_char ? mem_read8(addr + i * 2) : mem_read8(addr + i);
            uint8_t ca = per_char ? mem_read8(addr + i * 2 + 1) : attr;
            if (ch == 0x0D) x = 0;
            else if (ch == 0x0A) y++;
            else if (ch == 0x08) { if (x > 0) x--; }
            else {
                int10_write_cell(x, y, ch, ca, 0);
                if (++x >= c) { x = 0; y++; }
            }
            if (y >= r) {
                int10_scroll_up(1, 0, 0, c - 1, r - 1, 0x07);
                y = r - 1;
            }
        }
        if (al & 1) {
            mem_write8(0x450, (unsigned char)x);
            mem_write8(0x451, (unsigned char)y);
        }
        return 1;
    }
    // AH=12h/1Ah/30h are left to the BIOS INT 10h handler; returning partial
    // values here would diverge from it.
    default:
        return 0;
    }
}

// ---------------------------------------------------------------------------
// BIOS console mirror
// The 8086tiny BIOS prints through the emulator's putchar host call instead of
// writing B800. Mirror that stream into the text page (with minimal ANSI
// cursor/clear parsing) so the LCD and GET_TEXT show the guest screen.
// ---------------------------------------------------------------------------
static uint8_t g_term_x, g_term_y, g_term_attr;
static uint8_t g_term_esc, g_term_csi;
static uint8_t g_term_np;
static uint16_t g_term_param[4];

static void term_scroll(void)
{
    if (g_type != VT_TEXT)
        return;
    text_touch_all();
    uint8_t *base = text_base();
    int cells = g_cols * g_rows;
    if (cells <= g_cols)
        return;
    memmove(base, base + (uint32_t)g_cols * 2, (uint32_t)(cells - g_cols) * 2);
    for (int i = 0; i < g_cols; i++) {
        base[(uint32_t)(cells - g_cols + i) * 2] = ' ';
        base[(uint32_t)(cells - g_cols + i) * 2 + 1] = g_term_attr;
    }
}

static void term_newline(void)
{
    if (++g_term_y >= g_rows) {
        term_scroll();
        g_term_y = (uint8_t)(g_rows - 1);
    }
}

static void term_put_at(uint8_t ch)
{
    if (g_type != VT_TEXT)
        return;
    if (g_term_x >= g_cols) {
        g_term_x = 0;
        term_newline();
    }
    uint8_t *base = text_base();
    uint32_t idx = (uint32_t)g_term_y * g_cols + g_term_x;
    base[idx * 2] = ch;
    base[idx * 2 + 1] = g_term_attr;
    text_bit_set(g_text_dirty, g_term_y);      // direct write: mark the row
    g_term_x++;
}

void emu_term_putchar(unsigned char c)
{
    if (g_type != VT_TEXT)
        return;

    if (g_term_esc) {
        if (g_term_esc == 1) {
            if (c == '[') {
                g_term_esc = 2;
                g_term_csi = 1;
                g_term_np = 0;
                memset(g_term_param, 0, sizeof(g_term_param));
            } else {
                g_term_esc = 0;
            }
            return;
        }
        if (c >= '0' && c <= '9') {
            if (g_term_np < 4)
                g_term_param[g_term_np] = (uint16_t)(g_term_param[g_term_np] * 10 + (c - '0'));
        } else if (c == ';') {
            if (g_term_np < 3) g_term_np++;
        } else if (c >= 0x40 && c <= 0x7E) {
            int p0 = g_term_param[0] ? g_term_param[0] : 1;
            int p1 = g_term_param[1] ? g_term_param[1] : 1;
            switch (c) {
            case 'H':
            case 'f':
                g_term_y = (uint8_t)(p0 - 1);
                g_term_x = (uint8_t)(p1 - 1);
                if (g_term_y >= g_rows) g_term_y = (uint8_t)(g_rows - 1);
                if (g_term_x >= g_cols) g_term_x = (uint8_t)(g_cols - 1);
                break;
            case 'J':
                if (g_type == VT_TEXT) {
                    uint8_t *base = text_base();
                    int cells = g_cols * g_rows;
                    for (int i = 0; i < cells; i++) {
                        base[i * 2] = ' ';
                        base[i * 2 + 1] = g_term_attr;
                    }
                    g_term_x = g_term_y = 0;
                }
                break;
            case 'K':
                if (g_type == VT_TEXT) {
                    uint8_t *base = text_base();
                    for (int x = g_term_x; x < g_cols; x++) {
                        base[((uint32_t)g_term_y * g_cols + x) * 2] = ' ';
                        base[((uint32_t)g_term_y * g_cols + x) * 2 + 1] = g_term_attr;
                    }
                }
                break;
            case 'A':
                g_term_y = (uint8_t)(g_term_y > p0 ? g_term_y - p0 : 0);
                break;
            case 'B':
                g_term_y = (uint8_t)(g_term_y + p0 < g_rows ? g_term_y + p0 : g_rows - 1);
                break;
            case 'C':
                g_term_x = (uint8_t)(g_term_x + p0 < g_cols ? g_term_x + p0 : g_cols - 1);
                break;
            case 'D':
                g_term_x = (uint8_t)(g_term_x > p0 ? g_term_x - p0 : 0);
                break;
            default:
                break;
            }
            g_term_esc = 0;
            g_term_csi = 0;
        }
        return;
    }

    if (c == 0x1B) {
        g_term_esc = 1;
        return;
    }
    if (c == 0x0D) {
        g_term_x = 0;
    } else if (c == 0x0A) {
        term_newline();
    } else if (c == 0x08) {
        if (g_term_x > 0) g_term_x--;
    } else if (c == 0x09) {
        g_term_x = (uint8_t)((g_term_x + 8) & ~7);
        if (g_term_x >= g_cols) {
            g_term_x = 0;
            term_newline();
        }
    } else if (c == 0x07) {
        emu_sound_beep();
    } else if (c >= 0x20) {
        term_put_at(c);
    }
    mem_write8(0x450, g_term_x);
    mem_write8(0x451, g_term_y);
}

void emu_term_reset(void)
{
    g_term_x = 0;
    g_term_y = 0;
    g_term_attr = 0x07;
    g_term_esc = 0;
    g_term_csi = 0;
    g_term_np = 0;
}

// ---------------------------------------------------------------------------
// Public helpers
// ---------------------------------------------------------------------------
int emu_video_is_text(void) { return g_type == VT_TEXT; }

int emu_video_is_graphics(void) { return g_type != VT_TEXT; }

int emu_video_is_planar_color(void) { return g_type == VT_PLANAR && !is_mono_planar(); }

int emu_video_graphics_flag(void)
{
    return (g_type == VT_CGA2 || g_type == VT_CGA1 || g_type == VT_HGC ||
            g_type == VT_PLANAR || g_type == VT_VGA256 || g_type == VT_MCGA1);
}

void emu_video_geometry(int *cols, int *rows, int *cell_w, int *cell_h,
                        int *src_w, int *src_h)
{
    if (cols) *cols = g_cols;
    if (rows) *rows = g_rows;
    if (cell_w) *cell_w = g_cell_w;
    if (cell_h) *cell_h = g_cell_h;
    if (src_w) *src_w = g_src_w;
    if (src_h) *src_h = g_src_h;
}

void emu_video_mouse_state(int visible, int x, int y, int buttons)
{
    if (visible != g_mouse_visible || x != g_mouse_last_x || y != g_mouse_last_y) {
        g_mouse_last_x = x;
        g_mouse_last_y = y;
        if (g_type == VT_TEXT) {
            // Text mode passes character cells, not pixels. Repaint the cells
            // the cursor leaves and enters; build_text_panel_row() inverts the
            // cell at the new position.
            int old_row = g_mouse_visible ? g_mouse_y : -1;
            int new_row = visible ? y : -1;
            if (old_row >= 0)
                text_bit_set(g_text_dirty, old_row);
            if (new_row >= 0)
                text_bit_set(g_text_dirty, new_row);
            g_video_write_seq++;
        }
    }
    g_mouse_visible = visible;
    g_mouse_x = x;
    g_mouse_y = y;
    g_mouse_buttons = buttons;
}

void emu_video_mouse_moved(void)
{
    // Graphics modes have no firmware-drawn pointer; the guest owns the
    // cursor and repaints it through normal VRAM writes.
}

// ---------------------------------------------------------------------------
// ROM fonts for INT 1F / INT 43
// ---------------------------------------------------------------------------
// The font bytes are backed by Flash (see rom_fonts.c / stm86_mem.c block 31),
// so only the BIOS vectors need to be installed here.
void emu_video_install_bios_fonts(void)
{
    mem_write16(0x7C, 0xFA6E);
    mem_write16(0x7E, 0xF000);
    mem_write16(0x10C, 0xE000);
    mem_write16(0x10E, 0xF000);
}

// ---------------------------------------------------------------------------
// Init / reset
// ---------------------------------------------------------------------------
void emu_video_reset(void)
{
    memset(g_crtc, 0, sizeof(g_crtc));
    memset(g_seq, 0, sizeof(g_seq));
    memset(g_gfx, 0, sizeof(g_gfx));
    memset(g_attr, 0, sizeof(g_attr));
    memset(g_latch, 0, sizeof(g_latch));
    g_attr_flipflop = 0;
    g_dac_index = g_dac_comp = 0;
    g_hgc_graphics = 0;
    text_touch_all();
    memset(g_text_blink, 0, sizeof(g_text_blink));
    g_last_blink = -1;
    g_last_seq = g_video_write_seq;
    g_mouse_visible = 0;
    g_mouse_x = 320;
    g_mouse_y = 100;
    memset(g_row_dirty, 0, sizeof(g_row_dirty));
    g_row_dirty_any = 0;
    g_video_row_mode = 1;
    g_video_write_bytes = 0;
    refresh_interval_update();
    g_last_cursor_row = -1;
    g_repair_done = 0;
    g_last_gfx_ms = millis();
    g_gfx_full_streak = 0;
    g_gfx_sparse_streak = 0;
    g_panel_force = 1;
    g_last_present_seq = g_video_write_seq;
    apply_mode(3);
}

void emu_video_init(void)
{
    emu_video_reset();
}
