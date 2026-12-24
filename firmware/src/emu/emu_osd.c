// ============================================================================
// Top-right MIPS overlay
// ----------------------------------------------------------------------------
// The guest picture owns the whole panel. When enabled from the management
// menu (or PROTO_VIEW_OSD), a small black box with the current emulator speed
// is composited over the top-right corner. It is an overlay, not a strip: the
// picture is still rendered behind it.
// ============================================================================
#include <stdio.h>
#include <string.h>
#include "board.h"
#include "bsp/bsp_lcd.h"
#include "emu.h"
#include "emu_video.h"
#include "emu_osd.h"

extern const unsigned char g_font8x8[256][8];

#define OVL_LINE_H  14
#define OVL_Y       4
#define OVL_RIGHT   (LCD_PANEL_W - 4)
#define OVL_MIPS_W  88
#define OVL_FPS_W   72
#define OVL_CSIP_W  136

static int g_enable;                    // MIPS line (default off)
static int g_show_fps;                  // FPS line
static int g_show_csip;                 // CS:IP line
static uint32_t g_csip_ms;
static char g_msg[41];                  // last note, kept for API compatibility
static char g_shown_mips[16];
static char g_shown_fps[12];
static char g_shown_csip[20];

// Draw one 8-px font row of a string into the panel line buffer.
static void draw_text_row(uint16_t *dst, int x, const char *s, int ty,
                          uint16_t fg, uint16_t bg)
{
    for (int i = 0; s[i]; i++) {
        unsigned bits = g_font8x8[(unsigned char)s[i]][ty & 7];
        for (int c = 0; c < 8; c++) {
            int px = x + i * 8 + c;
            if (px < 0 || px >= LCD_PANEL_W)
                continue;
            dst[px] = (bits & (0x80u >> c)) ? fg : bg;
        }
    }
}

static int overlay_lines(void)
{
    return (g_enable ? 1 : 0) + (g_show_fps ? 1 : 0) + (g_show_csip ? 1 : 0);
}

// Use one shared box width for every enabled line so the stacked lines form a
// solid block. Per-line widths left live-picture notches between rows, which
// looked like holes whenever the screen content behind them updated.
static int overlay_width(void)
{
    int w = 0;
    if (g_enable && OVL_MIPS_W > w)
        w = OVL_MIPS_W;
    if (g_show_fps && OVL_FPS_W > w)
        w = OVL_FPS_W;
    if (g_show_csip && OVL_CSIP_W > w)
        w = OVL_CSIP_W;
    return w;
}

// Which text/width occupies display line `line` (0 = top).
static int overlay_line(int line, const char **text, int *width)
{
    int n = 0;
    if (g_enable) {
        if (n == line) {
            *text = g_shown_mips;
            *width = OVL_MIPS_W;
            return 1;
        }
        n++;
    }
    if (g_show_fps) {
        if (n == line) {
            *text = g_shown_fps;
            *width = OVL_FPS_W;
            return 1;
        }
        n++;
    }
    if (g_show_csip) {
        if (n == line) {
            *text = g_shown_csip;
            *width = OVL_CSIP_W;
            return 1;
        }
    }
    return 0;
}

static void mips_text(char *s, int cap)
{
    uint32_t v = emu_mips_x100();
    if (v > 999)
        v = 999;
    snprintf(s, cap, "%u.%02u MIPS", (unsigned)(v / 100),
             (unsigned)(v % 100));
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------
int emu_osd_row_active(int py)
{
    int n = overlay_lines();
    return n > 0 && py >= OVL_Y && py < OVL_Y + n * OVL_LINE_H;
}

// Called once per frame by the presenter. Only a changed line triggers a
// repaint; CS:IP is sampled at 10 Hz so a running guest does not force the
// overlay band to be rebuilt every single frame.
int emu_osd_repaint_needed(void)
{
    if (!overlay_lines())
        return 0;
    int changed = 0;

    if (g_enable) {
        char s[16];
        mips_text(s, sizeof(s));
        if (strcmp(s, g_shown_mips) != 0) {
            strncpy(g_shown_mips, s, sizeof(g_shown_mips) - 1);
            g_shown_mips[sizeof(g_shown_mips) - 1] = 0;
            changed = 1;
        }
    }

    if (g_show_fps) {
        char s[12];
        snprintf(s, sizeof(s), "%u FPS", (unsigned)emu_video_fps());
        if (strcmp(s, g_shown_fps) != 0) {
            strncpy(g_shown_fps, s, sizeof(g_shown_fps) - 1);
            g_shown_fps[sizeof(g_shown_fps) - 1] = 0;
            changed = 1;
        }
    }

    if (g_show_csip) {
        uint32_t now = millis();
        if (!g_shown_csip[0] || now - g_csip_ms >= 100u) {
            g_csip_ms = now;
            emu_status_t st;
            emu_get_status(&st);
            char s[20];
            snprintf(s, sizeof(s), "CS:IP %04X:%04X",
                     (unsigned)st.cs, (unsigned)st.ip);
            if (strcmp(s, g_shown_csip) != 0) {
                strncpy(g_shown_csip, s, sizeof(g_shown_csip) - 1);
                g_shown_csip[sizeof(g_shown_csip) - 1] = 0;
                changed = 1;
            }
        }
    }
    return changed;
}

void emu_osd_overlay_row(int py, uint16_t *dst, int w)
{
    if (!emu_osd_row_active(py))
        return;
    int rel = py - OVL_Y;
    int line = rel / OVL_LINE_H;
    const char *text = 0;
    int width = 0;
    if (!overlay_line(line, &text, &width))
        return;
    width = overlay_width();

    int x0 = OVL_RIGHT - width;
    int x1 = OVL_RIGHT;
    if (x0 < 0)
        x0 = 0;
    if (x1 > w)
        x1 = w;
    for (int px = x0; px < x1; px++)
        dst[px] = 0x0000;               // opaque box, picture behind it

    int ty = rel - line * OVL_LINE_H - 3;
    if (ty >= 0 && ty < 8 && text && text[0]) {
        int n = (int)strlen(text);
        int tx = OVL_RIGHT - 4 - n * 8;
        draw_text_row(dst, tx, text, ty, 0xFFFF, 0x0000);
    }
}

void emu_osd_set_enable(int on)
{
    if (g_enable != (on ? 1 : 0)) {
        g_shown_mips[0] = 0;            // first frame formats the text
        emu_video_force_full();         // repaint to add/remove/adjust boxes
    }
    g_enable = on ? 1 : 0;
}

int emu_osd_enabled(void)
{
    return g_enable;
}

void emu_osd_set_fps_enable(int on)
{
    if (g_show_fps != (on ? 1 : 0)) {
        g_shown_fps[0] = 0;
        emu_video_force_full();
    }
    g_show_fps = on ? 1 : 0;
}

int emu_osd_fps_enabled(void)
{
    return g_show_fps;
}

void emu_osd_set_csip_enable(int on)
{
    if (g_show_csip != (on ? 1 : 0)) {
        g_shown_csip[0] = 0;
        emu_video_force_full();
    }
    g_show_csip = on ? 1 : 0;
}

int emu_osd_csip_enabled(void)
{
    return g_show_csip;
}

void emu_osd_note(const char *msg)
{
    int i = 0;
    for (; msg && msg[i] && i < (int)sizeof(g_msg) - 1; i++)
        g_msg[i] = msg[i];
    g_msg[i] = 0;
}
