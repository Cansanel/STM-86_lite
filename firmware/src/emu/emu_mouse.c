// ============================================================================
// Microsoft-compatible mouse: INT 33h, PS/2 INT 15h C2xx, event callbacks
// ----------------------------------------------------------------------------
// Host coordinates are kept in the firmware's 640x400 logical screen; INT 33h
// converts them to text cells or source pixels on demand.
// ============================================================================
#include <string.h>
#include "stm86.h"
#include "emu_mouse.h"
#include "emu_video.h"
#include "emu_sound.h"

#define MOUSE_STUB_SEG 0xF000
#define MOUSE_STUB_OFF 0xC010
#define PS2_STUB_SEG   0xF000
#define PS2_STUB_OFF   0x2F00

typedef struct {
    int mask;
    int buttons;
} cb_event_t;

typedef struct {
    int dx, dy, buttons;
} ps2_packet_t;

static int g_vx = 320, g_vy = 200;      // 640x400 logical screen
static int g_buttons;
static int g_last_buttons;
static int g_installed;
static int g_show_level = -1;
static int g_disabled;
static int g_support = 1;               // master mouse support switch
static int g_touch_mouse = 1;           // touchscreen acts as mouse

static void ps2_clear(void);
static int g_hmin, g_hmax = 0xFFFF;
static int g_vmin, g_vmax = 0xFFFF;

static int g_press_count[3], g_release_count[3];
static int g_press_vx[3], g_press_vy[3];
static int g_release_vx[3], g_release_vy[3];

static int g_motion_vx, g_motion_vy;
static int g_mickey_x = 8, g_mickey_y = 16;
static int g_double_speed = 64;
static int g_sensitivity_x = 8, g_sensitivity_y = 8;
static int g_irq_rate;
static int g_language;
static int g_display_page;

// INT 33h AX=000Ch callback.
static uint16_t g_cb_mask, g_cb_seg, g_cb_off;
static cb_event_t g_cb_q[16];
static int g_cb_head, g_cb_count;

// Custom cursor (AX=0009/000A).
static int g_gfx_custom;
static int g_gfx_hot_x, g_gfx_hot_y;
static uint16_t g_gfx_screen[16], g_gfx_cursor[16];
static int g_text_custom;
static uint16_t g_text_and = 0x77FF, g_text_xor = 0x7700;

// PS/2 point-device interface.
static int g_ps2_enabled;
static int g_ps2_have_cb;
static uint16_t g_ps2_cb_seg, g_ps2_cb_off;
static int g_ps2_baseline_valid;
static int g_ps2_last_vx, g_ps2_last_vy;
static int g_ps2_rate = 100, g_ps2_resolution = 4, g_ps2_scaling = 1;
static int g_ps2_sent_buttons;
static ps2_packet_t g_ps2_q[8];
static int g_ps2_head, g_ps2_count;

static int mouse_visible(void)
{
    return g_support && g_installed && !g_disabled && g_show_level >= 0;
}

void emu_mouse_set_support(int on)
{
    int v = on ? 1 : 0;
    if (v == g_support)
        return;
    g_support = v;
    if (!v) {
        g_buttons = 0;
        g_last_buttons = 0;
        g_motion_vx = g_motion_vy = 0;
        g_cb_head = g_cb_count = 0;
        g_ps2_head = g_ps2_count = 0;
        g_ps2_sent_buttons = 0;
        g_ps2_baseline_valid = 0;
    } else {
        // Re-anchor PS/2 relative deltas at the current pointer position.
        ps2_clear();
        emu_video_mouse_moved();
    }
    emu_mouse_sync_cursor();
}

int emu_mouse_support_enabled(void)
{
    return g_support;
}

void emu_mouse_set_touch_enabled(int on)
{
    g_touch_mouse = on ? 1 : 0;
}

int emu_mouse_touch_enabled(void)
{
    return g_touch_mouse;
}

// ---------------------------------------------------------------------------
// Geometry conversion
// ---------------------------------------------------------------------------
static void video_geom(int *is_text, int *cols, int *rows, int *cw, int *ch,
                       int *sw, int *sh)
{
    int c, r, cellw, cellh, srcw, srch;
    emu_video_geometry(&c, &r, &cellw, &cellh, &srcw, &srch);
    if (is_text) *is_text = emu_video_is_text();
    if (cols) *cols = c;
    if (rows) *rows = r;
    if (cw) *cw = cellw;
    if (ch) *ch = cellh;
    if (sw) *sw = srcw;
    if (sh) *sh = srch;
}

static void virt_xy_to_dev(int vx, int vy, int *dx, int *dy)
{
    int is_text, cols, rows, cw, ch, sw, sh;
    video_geom(&is_text, &cols, &rows, &cw, &ch, &sw, &sh);
    if (is_text) {
        int px = (vx * sw + 320) / 640;
        int py = (vy * sh + 200) / 400;
        int col = px / (cw ? cw : 8);
        int row = py / (ch ? ch : 16);
        if (col < 0) col = 0;
        if (row < 0) row = 0;
        if (col >= cols) col = cols - 1;
        if (row >= rows) row = rows - 1;
        *dx = col;
        *dy = row;
    } else {
        int px = (vx * sw + 320) / 640;
        int py = (vy * sh + 200) / 400;
        if (px < 0) px = 0;
        if (py < 0) py = 0;
        if (px >= sw) px = sw - 1;
        if (py >= sh) py = sh - 1;
        *dx = px;
        *dy = py;
    }
}

static void virt_to_dev(int *dx, int *dy)
{
    virt_xy_to_dev(g_vx, g_vy, dx, dy);
}

static void dev_to_virt(int dx, int dy, int *vx, int *vy)
{
    int is_text, cols, rows, cw, ch, sw, sh;
    video_geom(&is_text, &cols, &rows, &cw, &ch, &sw, &sh);
    if (is_text) {
        int px = dx * (cw ? cw : 8) + (cw ? cw : 8) / 2;
        int py = dy * (ch ? ch : 16) + (ch ? ch : 16) / 2;
        *vx = px * 640 / (sw ? sw : 640);
        *vy = py * 400 / (sh ? sh : 400);
    } else {
        *vx = dx * 640 / (sw ? sw : 640);
        *vy = dy * 400 / (sh ? sh : 400);
    }
    if (*vx < 0) *vx = 0;
    if (*vy < 0) *vy = 0;
    if (*vx > 639) *vx = 639;
    if (*vy > 399) *vy = 399;
}

void emu_mouse_sync_cursor(void)
{
    int vis = mouse_visible();
    int dx = 0, dy = 0;
    virt_to_dev(&dx, &dy);
    emu_video_mouse_state(vis, dx, dy, g_buttons);
}

// ---------------------------------------------------------------------------
// Event helpers
// ---------------------------------------------------------------------------
static void cb_push(int mask)
{
    if (g_disabled || g_cb_mask == 0 || (g_cb_seg | g_cb_off) == 0)
        return;
    if (g_cb_count >= 16) {
        cb_event_t *e = &g_cb_q[(g_cb_head + g_cb_count - 1) & 15];
        e->mask |= mask;
        e->buttons = g_buttons;
        return;
    }
    cb_event_t *e = &g_cb_q[(g_cb_head + g_cb_count) & 15];
    e->mask = mask;
    e->buttons = g_buttons;
    g_cb_count++;
}

static int ps2_tail_buttons(void)
{
    if (g_ps2_count <= 0)
        return g_ps2_sent_buttons;
    return g_ps2_q[(g_ps2_head + g_ps2_count - 1) & 7].buttons;
}

static void ps2_push(int dx, int dy, int buttons)
{
    if (dx > 127) dx = 127;
    if (dx < -127) dx = -127;
    if (dy > 127) dy = 127;
    if (dy < -127) dy = -127;
    if (g_ps2_count >= 8) {
        ps2_packet_t *p = &g_ps2_q[(g_ps2_head + g_ps2_count - 1) & 7];
        p->dx += dx;
        p->dy += dy;
        if (p->dx > 127) p->dx = 127;
        if (p->dx < -127) p->dx = -127;
        if (p->dy > 127) p->dy = 127;
        if (p->dy < -127) p->dy = -127;
        p->buttons = buttons;
        return;
    }
    ps2_packet_t *p = &g_ps2_q[(g_ps2_head + g_ps2_count) & 7];
    p->dx = dx;
    p->dy = dy;
    p->buttons = buttons;
    g_ps2_count++;
}

static void ps2_clear(void)
{
    // Start from the current virtual pointer position (the BIOS/Windows cursor
    // starts at the screen centre, which matches g_vx/g_vy after reset). If
    // the first movement is treated as the baseline instead, its delta is
    // dropped and an absolute touchscreen stays permanently offset from the
    // PS/2 cursor.
    g_ps2_baseline_valid = 1;
    g_ps2_last_vx = g_vx;
    g_ps2_last_vy = g_vy;
    g_ps2_head = g_ps2_count = 0;
    g_ps2_sent_buttons = g_buttons;
}

static void post_update(int moved, int ev)
{
    int b;
    for (b = 0; b < 3; b++) {
        int mask = 1 << b;
        int now = (g_buttons & mask) != 0;
        int was = (g_last_buttons & mask) != 0;
        if (now && !was) {
            if (g_press_count[b] < 0x7FFF) g_press_count[b]++;
            g_press_vx[b] = g_vx;
            g_press_vy[b] = g_vy;
            ev |= 1 << (1 + 2 * b);
        } else if (!now && was) {
            if (g_release_count[b] < 0x7FFF) g_release_count[b]++;
            g_release_vx[b] = g_vx;
            g_release_vy[b] = g_vy;
            ev |= 1 << (2 + 2 * b);
        }
    }
    g_last_buttons = g_buttons;

    if (!g_disabled && g_cb_mask && (g_cb_seg | g_cb_off)) {
        int bits = ev & g_cb_mask;
        for (int i = 0; i < 7; i++)
            if (bits & (1 << i))
                cb_push(1 << i);
    }

    if (g_ps2_enabled && !g_disabled) {
        if (!g_ps2_baseline_valid) {
            g_ps2_baseline_valid = 1;
            g_ps2_last_vx = g_vx;
            g_ps2_last_vy = g_vy;
        }
        int is_text, cols, rows, cw, ch, sw, sh;
        video_geom(&is_text, &cols, &rows, &cw, &ch, &sw, &sh);
        // PS/2 packets carry source-pixel deltas. Convert absolute positions
        // through the same rounded pixel mapping used by virt_xy_to_dev and
        // then difference, so per-step integer truncation cannot accumulate
        // into a shrunken pointer travel (most visible for 640x480 / 720x400
        // where the 640x400 virtual lattice does not divide evenly).
        int old_px = (g_ps2_last_vx * sw + 320) / 640;
        int old_py = (g_ps2_last_vy * sh + 200) / 400;
        int new_px = (g_vx * sw + 320) / 640;
        int new_py = (g_vy * sh + 200) / 400;
        int dx = new_px - old_px;
        int dy = new_py - old_py;
        g_ps2_last_vx = g_vx;
        g_ps2_last_vy = g_vy;
        int btn_changed = (g_buttons != ps2_tail_buttons());
        if (moved || btn_changed) {
            do {
                int cx = dx > 127 ? 127 : (dx < -127 ? -127 : dx);
                int cy = dy > 127 ? 127 : (dy < -127 ? -127 : dy);
                ps2_push(cx, cy, g_buttons);
                dx -= cx;
                dy -= cy;
            } while (dx != 0 || dy != 0);
        }
    }
}

void emu_mouse_reset(void)
{
    g_vx = 320;
    g_vy = 200;
    g_buttons = g_last_buttons = 0;
    g_installed = 0;
    g_show_level = -1;
    g_disabled = 0;
    g_hmin = g_vmin = 0;
    g_hmax = g_vmax = 0xFFFF;
    memset(g_press_count, 0, sizeof(g_press_count));
    memset(g_release_count, 0, sizeof(g_release_count));
    memset(g_press_vx, 0, sizeof(g_press_vx));
    memset(g_press_vy, 0, sizeof(g_press_vy));
    memset(g_release_vx, 0, sizeof(g_release_vx));
    memset(g_release_vy, 0, sizeof(g_release_vy));
    g_motion_vx = g_motion_vy = 0;
    g_mickey_x = 8;
    g_mickey_y = 16;
    g_double_speed = 64;
    g_sensitivity_x = g_sensitivity_y = 8;
    g_irq_rate = 0;
    g_language = 0;
    g_display_page = 0;
    g_cb_mask = 0;
    g_cb_seg = g_cb_off = 0;
    g_cb_head = g_cb_count = 0;
    g_gfx_custom = 0;
    g_text_custom = 0;
    g_text_and = 0x77FF;
    g_text_xor = 0x7700;
    g_ps2_enabled = 0;
    g_ps2_have_cb = 0;
    g_ps2_cb_seg = g_ps2_cb_off = 0;
    g_ps2_rate = 100;
    g_ps2_resolution = 4;
    g_ps2_scaling = 1;
    ps2_clear();
    emu_mouse_sync_cursor();
}

void emu_mouse_set_buttons(int buttons)
{
    if (!g_support)
        return;
    int prev = g_buttons & 7;
    int next = buttons & 7;
    int moved = 0;
    g_buttons = next;
    if (prev != next)
        moved = 0;
    post_update(moved, 0);
    if (mouse_visible())
        emu_video_mouse_moved();
    emu_mouse_sync_cursor();
}

void emu_mouse_move_abs(int x, int y)
{
    if (!g_support)
        return;
    if (x < 0) x = 0;
    if (x > 639) x = 639;
    if (y < 0) y = 0;
    if (y > 399) y = 399;
    int dx = x - g_vx;
    int dy = y - g_vy;
    g_vx = x;
    g_vy = y;
    g_motion_vx += dx;
    g_motion_vy += dy;
    if (g_motion_vx > 32000) g_motion_vx = 32000;
    if (g_motion_vx < -32000) g_motion_vx = -32000;
    if (g_motion_vy > 32000) g_motion_vy = 32000;
    if (g_motion_vy < -32000) g_motion_vy = -32000;
    post_update(dx != 0 || dy != 0, (dx || dy) ? 0x01 : 0);
    emu_mouse_sync_cursor();
}

void emu_mouse_move_rel(int dx, int dy)
{
    if (!g_support)
        return;
    int x = g_vx + dx;
    int y = g_vy + dy;
    if (x < 0) x = 0;
    if (x > 639) x = 639;
    if (y < 0) y = 0;
    if (y > 399) y = 399;
    emu_mouse_move_abs(x, y);
}

void emu_mouse_get(int *x, int *y, int *buttons)
{
    if (x) *x = g_vx;
    if (y) *y = g_vy;
    if (buttons) *buttons = g_buttons;
}

int emu_mouse_graphics_cursor(unsigned short *screen, unsigned short *cursor,
                              int *hot_x, int *hot_y)
{
    if (!g_gfx_custom)
        return 0;
    memcpy(screen, g_gfx_screen, sizeof(g_gfx_screen));
    memcpy(cursor, g_gfx_cursor, sizeof(g_gfx_cursor));
    *hot_x = g_gfx_hot_x;
    *hot_y = g_gfx_hot_y;
    return 1;
}

int emu_mouse_visible(void) { return mouse_visible(); }
int emu_mouse_installed(void) { return g_installed; }

// ---------------------------------------------------------------------------
// INT 33h
// ---------------------------------------------------------------------------
static void clamp_position(void)
{
    if (g_vx < 0) g_vx = 0;
    if (g_vy < 0) g_vy = 0;
    if (g_vx > 639) g_vx = 639;
    if (g_vy > 399) g_vy = 399;
}

void emu_mouse_int33(void)
{
    unsigned int ax = regs16[REG_AX];

    if (!g_support) {
        // Behave as if no mouse driver/device is present.
        regs16[REG_AX] = 0;
        regs16[REG_BX] = 0;
        return;
    }
    if (g_disabled && ax != 0x001F && ax != 0x0020 && ax != 0x0000 && ax != 0x0021) {
        regs16[REG_AX] = 0;
        return;
    }

    switch (ax & 0xFFFF) {
    case 0x0000: {
        int saved_vx = g_vx, saved_vy = g_vy;
        emu_mouse_reset();
        g_installed = 1;
        g_vx = saved_vx;
        g_vy = saved_vy;
        regs16[REG_AX] = 0xFFFF;
        regs16[REG_BX] = 3;
        break;
    }
    case 0x0001:
        if (g_show_level < 100) g_show_level++;
        regs16[REG_AX] = 0xFFFF;
        emu_mouse_sync_cursor();
        break;
    case 0x0002:
        g_show_level--;
        regs16[REG_AX] = 0xFFFF;
        emu_mouse_sync_cursor();
        break;
    case 0x0003: {
        int dx, dy;
        virt_to_dev(&dx, &dy);
        regs16[REG_BX] = (unsigned short)g_buttons;
        regs16[REG_CX] = (unsigned short)dx;
        regs16[REG_DX] = (unsigned short)dy;
        regs16[REG_AX] = 0xFFFF;
        break;
    }
    case 0x0004: {
        int vx, vy;
        dev_to_virt((int)regs16[REG_CX], (int)regs16[REG_DX], &vx, &vy);
        g_vx = vx;
        g_vy = vy;
        clamp_position();
        emu_mouse_sync_cursor();
        break;
    }
    case 0x0005:
    case 0x0006: {
        int b = regs16[REG_BX];
        if (b < 0 || b > 2)
            break;
        int dx, dy;
        if (ax == 0x0005) {
            virt_xy_to_dev(g_press_vx[b], g_press_vy[b], &dx, &dy);
            regs16[REG_BX] = (unsigned short)g_press_count[b];
            regs16[REG_CX] = (unsigned short)dx;
            regs16[REG_DX] = (unsigned short)dy;
            g_press_count[b] = 0;
        } else {
            virt_xy_to_dev(g_release_vx[b], g_release_vy[b], &dx, &dy);
            regs16[REG_BX] = (unsigned short)g_release_count[b];
            regs16[REG_CX] = (unsigned short)dx;
            regs16[REG_DX] = (unsigned short)dy;
            g_release_count[b] = 0;
        }
        regs16[REG_AX] = (unsigned short)g_buttons;
        break;
    }
    case 0x0007:
        g_hmin = regs16[REG_CX];
        g_hmax = regs16[REG_DX];
        clamp_position();
        break;
    case 0x0008:
        g_vmin = regs16[REG_CX];
        g_vmax = regs16[REG_DX];
        clamp_position();
        break;
    case 0x0009: {
        uint32_t addr = ((uint32_t)regs16[REG_ES] << 4) + regs16[REG_DX];
        if ((regs16[REG_ES] | regs16[REG_DX]) == 0) {
            g_gfx_custom = 0;
        } else {
            for (int i = 0; i < 16; i++) {
                g_gfx_screen[i] = mem_read16(addr + i * 2);
                g_gfx_cursor[i] = mem_read16(addr + 32 + i * 2);
            }
            g_gfx_hot_x = regs16[REG_BX] & 15;
            g_gfx_hot_y = regs16[REG_CX] & 15;
            g_gfx_custom = 1;
        }
        break;
    }
    case 0x000A:
        g_text_and = regs16[REG_CX];
        g_text_xor = regs16[REG_DX];
        g_text_custom = 1;
        break;
    case 0x000B: {
        int mx = g_mickey_x > 0 ? g_mickey_x : 8;
        int my = g_mickey_y > 0 ? g_mickey_y : 16;
        regs16[REG_CX] = (unsigned short)(g_motion_vx * mx / 8);
        regs16[REG_DX] = (unsigned short)(g_motion_vy * my / 8);
        g_motion_vx = g_motion_vy = 0;
        break;
    }
    case 0x000C:
        g_cb_mask = regs16[REG_CX];
        g_cb_seg = regs16[REG_ES];
        g_cb_off = regs16[REG_DX];
        g_cb_head = g_cb_count = 0;
        break;
    case 0x000F:
        if (regs16[REG_CX] > 0) g_mickey_x = regs16[REG_CX];
        if (regs16[REG_DX] > 0) g_mickey_y = regs16[REG_DX];
        break;
    case 0x0013:
        g_double_speed = regs16[REG_BX] ? regs16[REG_BX] : 64;
        break;
    case 0x0014: {
        uint16_t om = g_cb_mask, os = g_cb_seg, oo = g_cb_off;
        g_cb_mask = regs16[REG_CX];
        g_cb_seg = regs16[REG_ES];
        g_cb_off = regs16[REG_DX];
        g_cb_head = g_cb_count = 0;
        regs16[REG_CX] = om;
        regs16[REG_DX] = oo;
        seg_set(REG_ES, os);
        break;
    }
    case 0x0015:
        regs16[REG_BX] = 64;
        break;
    case 0x0016: {
        uint32_t addr = ((uint32_t)regs16[REG_ES] << 4) + regs16[REG_DX];
        mem_write16(addr + 0, (unsigned short)g_vx);
        mem_write16(addr + 2, (unsigned short)g_vy);
        mem_write16(addr + 4, (unsigned short)g_buttons);
        mem_write16(addr + 6, (unsigned short)(g_show_level + 1));
        regs16[REG_AX] = 0;
        break;
    }
    case 0x0017: {
        uint32_t addr = ((uint32_t)regs16[REG_ES] << 4) + regs16[REG_DX];
        g_vx = mem_read16(addr + 0);
        g_vy = mem_read16(addr + 2);
        g_buttons = mem_read16(addr + 4) & 7;
        g_show_level = (int)mem_read16(addr + 6) - 1;
        clamp_position();
        emu_mouse_sync_cursor();
        regs16[REG_AX] = 0;
        break;
    }
    case 0x001A:
        g_sensitivity_x = regs16[REG_BX];
        g_sensitivity_y = regs16[REG_CX];
        g_double_speed = regs16[REG_DX] ? regs16[REG_DX] : 64;
        break;
    case 0x001C:
        g_irq_rate = regs16[REG_BX];
        break;
    case 0x001D:
        g_display_page = regs16[REG_BX];
        break;
    case 0x001E:
        regs16[REG_BX] = (unsigned short)g_display_page;
        break;
    case 0x001F:
        g_disabled = 1;
        g_show_level = -1;
        g_cb_mask = 0;
        g_motion_vx = g_motion_vy = 0;
        g_cb_head = g_cb_count = 0;
        regs16[REG_AX] = 0x001F;
        seg_set(REG_ES, MOUSE_STUB_SEG);
        regs16[REG_BX] = MOUSE_STUB_OFF;
        emu_mouse_sync_cursor();
        break;
    case 0x0020:
        g_disabled = 0;
        regs16[REG_AX] = 0x0020;
        emu_mouse_sync_cursor();
        break;
    case 0x0021: {
        int saved_vx = g_vx, saved_vy = g_vy;
        emu_mouse_reset();
        g_installed = 1;
        g_vx = saved_vx;
        g_vy = saved_vy;
        regs16[REG_AX] = 0xFFFF;
        regs16[REG_BX] = 3;
        break;
    }
    case 0x0022:
        g_language = regs16[REG_BX];
        break;
    case 0x0023:
        regs16[REG_AX] = (unsigned short)g_language;
        break;
    case 0x0024:
        regs16[REG_BX] = 0x0600;
        regs16[REG_CX] = 0x0400;
        break;
    default:
        regs16[REG_AX] = 0;
        break;
    }
}

// ---------------------------------------------------------------------------
// INT 15h PS/2
// ---------------------------------------------------------------------------
int emu_mouse_int15(void)
{
    unsigned int ax = regs16[REG_AX];

    if (!g_support) {
        if ((ax & 0xFF00) == 0xC000 || (ax & 0xFF00) == 0xC200) {
            regs8[REG_AH] = 0x01;
            set_CF(1);
            return 1;
        }
        return 0;
    }
    if ((ax & 0xFF00) == 0xC000) {
        uint32_t base = 0xF0000u + 0x1F00u;
        mem_write8(base + 0, 0x10);
        mem_write8(base + 1, 0x00);
        mem_write8(base + 2, 0xFC);   // PS/2 model
        mem_write8(base + 3, 0x00);
        mem_write8(base + 4, 0x00);
        seg_set(REG_ES, 0xF000);
        regs16[REG_BX] = 0x1F00;
        set_CF(0);
        return 1;
    }
    if ((ax & 0xFF00) != 0xC200)
        return 0;

    int func = ax & 0xFF;
    int bh = (regs16[REG_BX] >> 8) & 0xFF;
    int ok = 1, err = 0x01;

    switch (func) {
    case 0x00:
        if (bh > 1) { ok = 0; err = 0x02; break; }
        g_ps2_enabled = (bh == 1);
        ps2_clear();
        break;
    case 0x01:
        g_ps2_enabled = 0;
        ps2_clear();
        g_ps2_rate = 100;
        g_ps2_resolution = 4;
        g_ps2_scaling = 1;
        regs16[REG_BX] = 0x00AA;
        break;
    case 0x02: {
        static const int rates[7] = {10, 20, 40, 60, 80, 100, 200};
        if (bh > 6) { ok = 0; err = 0x02; break; }
        g_ps2_rate = rates[bh];
        break;
    }
    case 0x03:
        if (bh > 3) { ok = 0; err = 0x02; break; }
        g_ps2_resolution = 1 << bh;
        break;
    case 0x04:
        regs16[REG_BX] = 0x0000;
        break;
    case 0x05:
        if (bh < 1 || bh > 8) { ok = 0; err = 0x02; break; }
        g_ps2_enabled = 0;
        ps2_clear();
        g_ps2_rate = 100;
        g_ps2_resolution = 4;
        g_ps2_scaling = 1;
        regs16[REG_BX] = 0x0000;
        break;
    case 0x06:
        if (bh > 1) { ok = 0; err = 0x02; break; }
        g_ps2_scaling = bh ? 2 : 1;
        break;
    case 0x07:
        g_ps2_cb_off = regs16[REG_BX];
        g_ps2_cb_seg = regs16[REG_ES];
        g_ps2_have_cb = (g_ps2_cb_off | g_ps2_cb_seg) != 0;
        {
            uint32_t base = 0xF0000u + 0x2F40u;
            mem_write16(base + 0, g_ps2_have_cb ? g_ps2_cb_off : 0);
            mem_write16(base + 2, g_ps2_have_cb ? g_ps2_cb_seg : 0);
            mem_write16(0x74 * 4, PS2_STUB_OFF);
            mem_write16(0x74 * 4 + 2, PS2_STUB_SEG);
        }
        break;
    case 0x08:
        break;
    default:
        ok = 0;
        break;
    }

    if (ok) {
        regs8[REG_AH] = 0;
        set_CF(0);
    } else {
        regs8[REG_AH] = (unsigned char)err;
        set_CF(1);
    }
    return 1;
}

// ---------------------------------------------------------------------------
// Event injection for the CPU (PS/2 IRQ12 + INT 33h AX=000C)
// ---------------------------------------------------------------------------
int emu_mouse_ps2_ready(void)
{
    return g_support && g_ps2_enabled && g_ps2_have_cb && g_ps2_count > 0;
}

int emu_mouse_take_ps2_event(unsigned short *status, unsigned short *x,
                             unsigned short *y, unsigned short *seg,
                             unsigned short *off)
{
    if (!g_support || !g_ps2_enabled || !g_ps2_have_cb || g_ps2_count <= 0)
        return 0;
    ps2_packet_t p = g_ps2_q[g_ps2_head];
    g_ps2_head = (g_ps2_head + 1) & 7;
    g_ps2_count--;
    g_ps2_sent_buttons = p.buttons;

    unsigned int st = 0x08 | (p.buttons & 7);
    if (p.dx < 0) st |= 0x10;
    int ydata = -p.dy;
    if (ydata < 0) st |= 0x20;
    *status = (unsigned short)st;
    *x = (unsigned short)(uint8_t)(int8_t)p.dx;
    *y = (unsigned short)(uint8_t)(int8_t)ydata;
    *seg = g_ps2_cb_seg;
    *off = g_ps2_cb_off;
    return 1;
}

int emu_mouse_cb_ready(void)
{
    return g_support && !g_disabled && g_cb_mask != 0 &&
           (g_cb_seg | g_cb_off) != 0 && g_cb_count > 0;
}

int emu_mouse_take_cb_event(unsigned short *mask, unsigned short *buttons,
                            unsigned short *x, unsigned short *y,
                            unsigned short *mx, unsigned short *my,
                            unsigned short *seg, unsigned short *off)
{
    if (!emu_mouse_cb_ready())
        return 0;
    cb_event_t e = g_cb_q[g_cb_head];
    g_cb_head = (g_cb_head + 1) & 15;
    g_cb_count--;

    int dx, dy;
    virt_to_dev(&dx, &dy);
    *mask = (unsigned short)e.mask;
    *buttons = (unsigned short)e.buttons;
    *x = (unsigned short)dx;
    *y = (unsigned short)dy;
    *mx = (unsigned short)(g_motion_vx * (g_mickey_x > 0 ? g_mickey_x : 8) / 8);
    *my = (unsigned short)(g_motion_vy * (g_mickey_y > 0 ? g_mickey_y : 16) / 8);
    *seg = g_cb_seg;
    *off = g_cb_off;
    return 1;
}
